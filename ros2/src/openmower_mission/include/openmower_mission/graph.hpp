#pragma once

#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>
#include <yasmin/state_machine.hpp>

#include "openmower_mission/mission.hpp"

namespace openmower_mission {

class Graph {
 public:
  /// Validate the XML chart and permitted passive plugins, then wait for the initial state.
  Graph(const std::filesystem::path& file, State initial,
        const std::vector<std::string>& passive_plugins = {"openmower_mission/IdleInspection"});
  /// Request shutdown and detach the worker if a plugin exceeds the bounded wait.
  ~Graph();

  /// Submit a built-in outcome and return the committed destination or throw on timeout.
  std::string dispatch(std::string_view outcome);
  /// Queue a fault or hardware trip, giving hardware trips priority.
  void interrupt(std::string_view outcome);
  /// Consume the oldest queued state entry without waiting for a transition.
  std::optional<std::string> take_transition();
  /// Look up the built-in behavior for a chart ID, if present.
  std::optional<State> behavior(std::string_view id) const;

  /// Expose the running YASMIN chart for transition inspection and visualization.
  const yasmin::StateMachine::SharedPtr& machine() const {
    return machine_;
  }

 private:
  class Mailbox;
  class Loader;
  std::shared_ptr<Mailbox> mailbox_;
  std::shared_ptr<Loader> loader_;
  yasmin::StateMachine::SharedPtr machine_;
  std::thread worker_;
  std::map<std::string, State, std::less<>> behaviors_;
};

}  // namespace openmower_mission
