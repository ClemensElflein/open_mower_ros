#pragma once

#include <chrono>
#include <optional>
#include <string>
#include <yasmin/state.hpp>

namespace openmower_mission {

// A passive state runs with drive and blade inhibited, with no authorized goal.
// Installed plug-ins should return promptly from observe(), optionally waiting
// for another observation by returning std::nullopt.
class PassiveMissionState : public yasmin::State {
 public:
  /// Reserve mission interrupts alongside the plugin's own completion outcomes.
  explicit PassiveMissionState(yasmin::Outcomes outcomes);
  /// Poll observations and host interrupts until an outcome is ready.
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) final;

 protected:
  /// Return a normal outcome or no value to keep observing. Elapsed time starts at state entry.
  virtual std::optional<std::string> observe(std::chrono::steady_clock::duration elapsed) = 0;
};

}  // namespace openmower_mission
