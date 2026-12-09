#pragma once

#include <condition_variable>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <yasmin/state_machine.hpp>

#include "openmower_mission/mission.hpp"

namespace openmower_mission {

// YASMIN runs the installed chart. The ROS worker submits an outcome and waits
// for the state entry before dispatching that state's effects.
class Graph {
 public:
  Graph(const std::filesystem::path& file, State initial);
  ~Graph();
  void move(State state);
  const yasmin::StateMachine::SharedPtr& machine() const {
    return machine_;
  }

 private:
  class Mailbox;
  std::shared_ptr<Mailbox> mailbox_;
  yasmin::StateMachine::SharedPtr machine_;
  std::thread worker_;
};

}  // namespace openmower_mission
