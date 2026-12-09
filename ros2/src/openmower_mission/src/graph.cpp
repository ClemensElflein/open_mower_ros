#include "openmower_mission/graph.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <functional>
#include <pluginlib/class_list_macros.hpp>
#include <set>
#include <stdexcept>

namespace openmower_mission {
namespace {

using ReceiveOutcome = std::function<std::string()>;
constexpr char kMailbox[] = "openmower_mission_event_source";

yasmin::Outcomes all_outcomes() {
  yasmin::Outcomes values{"Shutdown"};
  for (const auto state : states) values.emplace(name(state));
  return values;
}

std::string required(const tinyxml2::XMLElement& element, const char* attribute) {
  const auto* value = element.Attribute(attribute);
  if (!value || !*value) throw std::runtime_error(std::string("Missing chart attribute ") + attribute);
  return value;
}

}  // namespace

class MissionState final : public yasmin::State {
 public:
  // The editor discovers this plugin. The running machine uses the same class
  // with only the outcomes connected in the installed XML.
  MissionState() : yasmin::State(all_outcomes()) {
  }
  explicit MissionState(yasmin::Outcomes values) : yasmin::State(std::move(values)) {
  }

  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override {
    return blackboard->get<ReceiveOutcome>(kMailbox)();
  }
};

class Graph::Mailbox {
 public:
  std::mutex mutex;
  std::condition_variable changed;
  std::string requested;
  std::string active;
  std::exception_ptr error;
  bool stopping{false};

  std::string receive() {
    std::unique_lock lock(mutex);
    changed.wait(lock, [this] { return stopping || !requested.empty(); });
    return stopping ? "Shutdown" : std::exchange(requested, {});
  }

  void entered(const std::string& state) {
    std::lock_guard lock(mutex);
    active = state;
    changed.notify_all();
  }
};

Graph::Graph(const std::filesystem::path& file, State initial) : mailbox_(std::make_shared<Mailbox>()) {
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
  for (auto* element = root->FirstChildElement("State"); element; element = element->NextSiblingElement("State")) {
    const auto id = required(*element, "name");
    if (required(*element, "class") != "openmower_mission/MissionState" ||
        std::ranges::none_of(states, [&id](auto state) { return name(state) == id; })) {
      throw std::runtime_error("No mission behavior registered for " + id);
    }
    yasmin::Outcomes connected;
    yasmin::Transitions edges;
    for (auto* edge = element->FirstChildElement("Transition"); edge; edge = edge->NextSiblingElement("Transition")) {
      const auto outcome = required(*edge, "from");
      if (outcome != required(*edge, "to") || !connected.insert(outcome).second) {
        throw std::runtime_error("Invalid transition outcome in " + id);
      }
      edges.emplace(outcome, outcome);
    }
    if (!connected.contains("Shutdown") || !registered.insert(id).second) {
      throw std::runtime_error("Missing shutdown transition or duplicate state " + id);
    }
    machine_->add_state(id, std::make_shared<MissionState>(std::move(connected)), edges);
  }
  if (registered.size() != states.size()) throw std::runtime_error("Incomplete mission chart");

  // A state must be reachable from the default entry even if this process
  // restores directly into a paused job or a latched trip.
  std::set<std::string> reachable{std::string(name(State::Ready))};
  const auto& transitions = machine_->get_transitions();
  for (std::size_t previous = 0; previous != reachable.size();) {
    previous = reachable.size();
    for (const auto& [source, edges] : transitions) {
      if (!reachable.contains(source)) continue;
      for (const auto& [outcome, target] : edges) {
        if (target != "Shutdown") reachable.insert(target);
      }
    }
  }
  if (registered != reachable) throw std::runtime_error("Invalid or unreachable mission chart target");
  machine_->set_start_state(std::string(name(initial)));
  machine_->validate(true);
  machine_->add_start_cb([mailbox = mailbox_](const auto&, const auto& state) { mailbox->entered(state); });
  machine_->add_transition_cb(
      [mailbox = mailbox_](const auto&, const auto&, const auto& target, const auto&) { mailbox->entered(target); });
  const auto blackboard = std::make_shared<yasmin::Blackboard>();
  blackboard->set<ReceiveOutcome>(kMailbox, [mailbox = mailbox_] { return mailbox->receive(); });
  worker_ = std::thread([machine = machine_, mailbox = mailbox_, blackboard] {
    try {
      (*machine)(blackboard);
    } catch (...) {
      std::lock_guard lock(mailbox->mutex);
      mailbox->error = std::current_exception();
      mailbox->changed.notify_all();
    }
  });
  try {
    move(initial);
  } catch (...) {
    worker_.join();
    throw;
  }
}

Graph::~Graph() {
  {
    std::lock_guard lock(mailbox_->mutex);
    mailbox_->stopping = true;
    mailbox_->changed.notify_all();
  }
  worker_.join();
}

void Graph::move(State target) {
  const std::string state(name(target));
  std::unique_lock lock(mailbox_->mutex);
  mailbox_->changed.wait(lock, [&] { return mailbox_->error || !mailbox_->active.empty(); });
  if (mailbox_->error) std::rethrow_exception(mailbox_->error);
  if (mailbox_->active == state) return;
  if (!machine_->get_transitions().at(mailbox_->active).contains(state)) {
    throw std::logic_error("Illegal mission chart transition from " + mailbox_->active + " to " + state);
  }
  mailbox_->requested = state;
  mailbox_->changed.notify_all();
  mailbox_->changed.wait(lock, [&] { return mailbox_->error || mailbox_->active == state; });
  if (mailbox_->error) std::rethrow_exception(mailbox_->error);
}

}  // namespace openmower_mission

PLUGINLIB_EXPORT_CLASS(openmower_mission::MissionState, yasmin::State)
