#include "openmower_mission/graph.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <pluginlib/class_list_macros.hpp>
#include <pluginlib/class_loader.hpp>
#include <set>
#include <stdexcept>
#include <utility>

#include "openmower_mission/passive_state.hpp"

namespace openmower_mission {
namespace {

using namespace std::chrono_literals;
using ReceiveOutcome = std::function<std::string()>;
using ReceiveInterrupt = std::function<std::optional<std::string>()>;
/// Blackboard key for the host's blocking outcome receiver.
constexpr char kMissionInput[] = "openmower_mission_event_source";
/// Blackboard key for the interrupt receiver polled by passive plugins.
constexpr char kPassiveInterrupt[] = "openmower_mission_passive_interrupt";
/// XML plugin identifier reserved for host-controlled mission behaviors.
constexpr char kMissionClass[] = "openmower_mission/MissionState";

/// Read a required nonempty XML attribute or report its name in the chart error.
std::string required(const tinyxml2::XMLElement& element, const char* attribute) {
  const auto* value = element.Attribute(attribute);
  if (!value || !*value) throw std::runtime_error(std::string("Missing chart attribute ") + attribute);
  return value;
}

/// Identify outcomes reserved for host interruption and shutdown.
bool interrupt_outcome(std::string_view value) {
  return value == "hardware_trip" || value == "fault" || value == "Shutdown";
}

/// Extend plugin outcomes with host interrupts, rejecting naming conflicts.
yasmin::Outcomes add_interrupts(yasmin::Outcomes outcomes) {
  for (const auto& value : outcomes) {
    if (interrupt_outcome(value)) throw std::invalid_argument("Passive state outcome is reserved: " + value);
  }
  outcomes.insert({"hardware_trip", "fault", "Shutdown"});
  return outcomes;
}

}  // namespace

PassiveMissionState::PassiveMissionState(yasmin::Outcomes outcomes)
    : yasmin::State(add_interrupts(std::move(outcomes))) {
}

std::string PassiveMissionState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  const auto start = std::chrono::steady_clock::now();
  const auto receive = blackboard->contains(kPassiveInterrupt) ? blackboard->get<ReceiveInterrupt>(kPassiveInterrupt)
                                                               : ReceiveInterrupt{};
  for (;;) {
    if (receive) {
      if (auto result = receive()) return *result;
    }
    if (auto result = observe(std::chrono::steady_clock::now() - start)) {
      if (interrupt_outcome(*result)) throw std::logic_error("Passive state emitted a reserved outcome");
      return *result;
    }
    if (!receive) std::this_thread::sleep_for(50ms);
  }
}

class MissionState final : public yasmin::State {
 public:
  /// Register the complete built-in outcome set for plugin construction.
  MissionState() : yasmin::State(mission_outcomes()) {
  }
  /// Limit the state's accepted outcomes to those supplied by the chart.
  explicit MissionState(yasmin::Outcomes outcomes) : yasmin::State(std::move(outcomes)) {
  }

  /// Block until the mission supplies the next outcome through the blackboard.
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override {
    return blackboard->get<ReceiveOutcome>(kMissionInput)();
  }
};

class Graph::Loader {
 public:
  pluginlib::ClassLoader<yasmin::State> plugins{"yasmin", "yasmin::State"};
};

class Graph::Mailbox {
 public:
  std::mutex mutex;
  std::condition_variable changed;
  std::string requested;
  std::string active;
  std::deque<std::string> entered;
  std::exception_ptr error;
  bool stopping{false};
  bool finished{false};

  /// Wait for a host request and consume it, giving shutdown precedence.
  std::string receive() {
    std::unique_lock lock(mutex);
    changed.wait(lock, [this] { return stopping || !requested.empty(); });
    return stopping ? "Shutdown" : std::exchange(requested, {});
  }

  /// Wait briefly for an interrupt so passive plugins can continue observing.
  std::optional<std::string> receive_interrupt() {
    std::unique_lock lock(mutex);
    changed.wait_for(lock, 50ms, [this] { return stopping || !requested.empty(); });
    if (stopping) return "Shutdown";
    if (requested.empty()) return std::nullopt;
    return std::exchange(requested, {});
  }

  /// Record the active state and enqueue committed transitions for the mission thread.
  void visit(const std::string& state, bool transition) {
    std::lock_guard lock(mutex);
    active = state;
    if (transition) entered.push_back(state);
    changed.notify_all();
  }

  /// Propagate worker failure or an unexpected chart exit while holding the mailbox lock.
  void check() const {
    if (error) std::rethrow_exception(error);
    if (finished) throw std::runtime_error("Mission chart stopped unexpectedly");
  }
};

Graph::Graph(const std::filesystem::path& file, State initial, const std::vector<std::string>& passive_plugins)
    : mailbox_(std::make_shared<Mailbox>()) {
  tinyxml2::XMLDocument document;
  if (document.LoadFile(file.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error(std::string("Cannot load mission chart: ") + document.ErrorStr());
  }
  const auto* root = document.FirstChildElement("StateMachine");
  if (!root || required(*root, "outcomes") != "Shutdown" || required(*root, "start_state") != name(State::Ready)) {
    throw std::runtime_error("Invalid mission chart root");
  }
  machine_ = std::make_shared<yasmin::StateMachine>(required(*root, "name"), yasmin::Outcomes{"Shutdown"});
  std::set<std::string> registered;
  constexpr std::array composable{State::Planning, State::Transit,        State::SpinUp,
                                  State::Transfer, State::NavigationTest, State::DockTransit};
  for (auto* element = root->FirstChildElement("State"); element; element = element->NextSiblingElement("State")) {
    const auto id = required(*element, "name");
    const auto type = required(*element, "class");
    auto state = builtin_state(id);
    if (const auto* role = element->Attribute("behavior")) {
      const auto builtin = builtin_state(role);
      if (state || !builtin || std::ranges::find(composable, *builtin) == composable.end()) {
        throw std::runtime_error("Invalid composition of a hosted mission behavior in " + id);
      }
      state = builtin;
    }
    if (required(*element, "type") != "cpp" || !registered.insert(id).second ||
        (state.has_value() != (type == kMissionClass))) {
      throw std::runtime_error("Invalid mission state implementation for " + id);
    }
    if (state) behaviors_.emplace(id, *state);
  }
  for (auto* element = root->FirstChildElement("State"); element; element = element->NextSiblingElement("State")) {
    const auto id = required(*element, "name");
    const auto type = required(*element, "class");
    const auto state = behavior(id);
    yasmin::Outcomes connected;
    yasmin::Transitions edges;
    for (auto* edge = element->FirstChildElement("Transition"); edge; edge = edge->NextSiblingElement("Transition")) {
      const auto outcome = required(*edge, "from");
      const auto destination = required(*edge, "to");
      const auto target = behavior(destination).value_or(State::Extension);
      bool allowed = false;
      if (outcome == "Shutdown") {
        allowed = destination == "Shutdown";
      } else if (state || interrupt_outcome(outcome)) {
        allowed = destination != "Shutdown" && allowed_destination(outcome, target);
        if (outcome == "idle_entered") allowed = allowed && state == State::Ready;
      } else {
        allowed = destination != "Shutdown" && target != State::Emergency;
      }
      if (!allowed || !connected.insert(outcome).second) {
        throw std::runtime_error("Unsafe or duplicate transition " + id + " / " + outcome + " -> " + destination);
      }
      edges.emplace(outcome, destination);
    }
    if (!connected.contains("Shutdown") || (state != State::Emergency && !connected.contains("hardware_trip")) ||
        (!state && !connected.contains("fault"))) {
      throw std::runtime_error("Missing safety transition in " + id);
    }

    yasmin::State::SharedPtr behavior;
    if (state) {
      behavior = std::make_shared<MissionState>(connected);
    } else {
      if (std::ranges::find(passive_plugins, type) == passive_plugins.end()) {
        throw std::runtime_error("Unapproved passive plug-in: " + type);
      }
      if (!loader_) loader_ = std::make_shared<Loader>();
      behavior = loader_->plugins.createSharedInstance(type);
      if (!std::dynamic_pointer_cast<PassiveMissionState>(behavior)) {
        throw std::runtime_error("Extension must implement PassiveMissionState: " + id);
      }
      if (behavior->get_outcomes() != connected) {
        throw std::runtime_error("Extension outcomes do not match its XML edges: " + id);
      }
    }
    machine_->add_state(id, std::move(behavior), edges);
  }
  for (const auto state : states) {
    if (!is_recovery_state(state) && !registered.contains(std::string(name(state)))) {
      throw std::runtime_error("Incomplete mission chart");
    }
  }
  if (registered.contains(std::string(name(State::RecoveryBackup))) !=
      registered.contains(std::string(name(State::RecoveryForward)))) {
    throw std::runtime_error("An approach recovery chart must define both manoeuvre states");
  }

  // Check initial reachability and every target independently of restoring
  // directly into a paused job or a latched trip.
  std::set<std::string> reachable{std::string(name(State::Ready))};
  const auto& transitions = machine_->get_transitions();
  for (const auto& [source, edges] : transitions) {
    for (const auto& [outcome, target] : edges) {
      if (target != "Shutdown" && !registered.contains(target)) {
        throw std::runtime_error("Unknown chart target from " + source + " / " + outcome + ": " + target);
      }
    }
  }
  // Every passive exit must be legal for every host outcome that can reach it.
  // An idle hook therefore cannot exit into a motion state. A hook on an
  // already-verified cut can compose the existing authorized transit.
  for (const auto& [source, edges] : transitions) {
    if (!behavior(source)) continue;
    for (const auto& [entry_outcome, initial_target] : edges) {
      if (initial_target == "Shutdown" || behavior(initial_target)) continue;
      std::set<std::string> visited;
      std::deque<std::string> pending{initial_target};
      while (!pending.empty()) {
        auto extension = std::move(pending.front());
        pending.pop_front();
        if (!visited.insert(extension).second) continue;
        for (const auto& [signal, target] : transitions.at(extension)) {
          if (interrupt_outcome(signal)) continue;
          if (const auto builtin = behavior(target)) {
            if (!allowed_destination(entry_outcome, *builtin)) {
              throw std::runtime_error("Unsafe passive exit " + extension + " -> " + target + " after " + source +
                                       " / " + entry_outcome);
            }
          } else {
            pending.push_back(target);
          }
        }
      }
    }
  }

  for (std::size_t previous = 0; previous != reachable.size();) {
    previous = reachable.size();
    for (const auto& [source, edges] : transitions) {
      if (!reachable.contains(source)) continue;
      for (const auto& [outcome, target] : edges) {
        if (target != "Shutdown") reachable.insert(target);
      }
    }
  }
  for (const auto& id : registered) {
    if (reachable.contains(id)) continue;
    const auto builtin = builtin_state(id);
    if (!builtin ||
        !std::ranges::any_of(reachable, [&](const auto& reachable_id) { return behavior(reachable_id) == builtin; })) {
      throw std::runtime_error("Unreachable mission chart state: " + id);
    }
  }

  for (const auto& [id, state] : behaviors_) {
    const auto base = std::string(name(state));
    if (id == base) continue;
    const auto& alias_edges = transitions.at(id);
    const auto& base_edges = transitions.at(base);
    if (alias_edges.size() != base_edges.size() ||
        !std::ranges::all_of(base_edges, [&](const auto& edge) { return alias_edges.contains(edge.first); })) {
      throw std::runtime_error("A hosted mission behavior must retain the outcomes of " + base + ": " + id);
    }
  }

  machine_->set_start_state(std::string(name(initial)));
  machine_->validate(true);
  machine_->add_start_cb([mailbox = mailbox_](const auto&, const auto& state) { mailbox->visit(state, false); });
  machine_->add_transition_cb([mailbox = mailbox_](const auto&, const auto&, const auto& target, const auto&) {
    mailbox->visit(target, true);
  });
  const auto blackboard = std::make_shared<yasmin::Blackboard>();
  blackboard->set<ReceiveOutcome>(kMissionInput, [mailbox = mailbox_] { return mailbox->receive(); });
  blackboard->set<ReceiveInterrupt>(kPassiveInterrupt, [mailbox = mailbox_] { return mailbox->receive_interrupt(); });
  worker_ = std::thread([loader = loader_, machine = machine_, mailbox = mailbox_, blackboard] {
    (void)loader;
    try {
      (*machine)(blackboard);
    } catch (...) {
      std::lock_guard lock(mailbox->mutex);
      mailbox->error = std::current_exception();
    }
    std::lock_guard lock(mailbox->mutex);
    mailbox->finished = true;
    mailbox->changed.notify_all();
  });
  std::unique_lock lock(mailbox_->mutex);
  mailbox_->changed.wait(lock, [&] { return mailbox_->finished || !mailbox_->active.empty(); });
  if (mailbox_->finished) {
    lock.unlock();
    worker_.join();
    mailbox_->check();
  }
}

Graph::~Graph() {
  std::unique_lock lock(mailbox_->mutex);
  mailbox_->stopping = true;
  mailbox_->changed.notify_all();
  const bool finished = mailbox_->changed.wait_for(lock, 1s, [&] { return mailbox_->finished; });
  lock.unlock();
  if (finished)
    worker_.join();
  else
    worker_.detach();  // A faulty native plug-in cannot hold process shutdown.
}

std::optional<State> Graph::behavior(std::string_view id) const {
  const auto found = behaviors_.find(id);
  return found == behaviors_.end() ? std::nullopt : std::optional<State>{found->second};
}

std::string Graph::dispatch(std::string_view outcome) {
  std::unique_lock lock(mailbox_->mutex);
  mailbox_->check();
  if (!behavior(mailbox_->active) || !mailbox_->requested.empty() || !mailbox_->entered.empty() ||
      !machine_->get_transitions().at(mailbox_->active).contains(std::string(outcome))) {
    throw std::logic_error("Cannot dispatch " + std::string(outcome) + " from " + mailbox_->active);
  }
  mailbox_->requested = outcome;
  mailbox_->changed.notify_all();
  if (!mailbox_->changed.wait_for(lock, 500ms, [&] { return mailbox_->finished || !mailbox_->entered.empty(); })) {
    throw std::runtime_error("Mission chart did not commit " + std::string(outcome));
  }
  mailbox_->check();
  auto entered = std::move(mailbox_->entered.front());
  mailbox_->entered.pop_front();
  return entered;
}

void Graph::interrupt(std::string_view outcome) {
  std::lock_guard lock(mailbox_->mutex);
  if (mailbox_->finished || mailbox_->active == name(State::Emergency)) return;
  if (outcome != "hardware_trip" && outcome != "fault") throw std::logic_error("Invalid chart interrupt");
  if (outcome == "fault" && mailbox_->requested == "hardware_trip") return;
  if (!machine_->get_transitions().at(mailbox_->active).contains(std::string(outcome))) return;
  mailbox_->requested = outcome;
  mailbox_->changed.notify_all();
}

std::optional<std::string> Graph::take_transition() {
  std::lock_guard lock(mailbox_->mutex);
  mailbox_->check();
  if (mailbox_->entered.empty()) return std::nullopt;
  auto entered = std::move(mailbox_->entered.front());
  mailbox_->entered.pop_front();
  return entered;
}

}  // namespace openmower_mission

PLUGINLIB_EXPORT_CLASS(openmower_mission::MissionState, yasmin::State)
