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
  Graph(const std::filesystem::path& file, State initial,
        const std::vector<std::string>& passive_plugins = {"openmower_mission/IdleInspection"});
  ~Graph();

  std::string dispatch(std::string_view outcome);
  void interrupt(std::string_view outcome);
  std::optional<std::string> take_transition();
  std::optional<State> behavior(std::string_view id) const;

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
