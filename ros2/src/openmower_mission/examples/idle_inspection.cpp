#include <chrono>
#include <pluginlib/class_list_macros.hpp>

#include "openmower_mission/passive_state.hpp"

namespace openmower_mission {

class IdleInspection final : public PassiveMissionState {
 public:
  /// Register the example's single normal completion outcome.
  IdleInspection() : PassiveMissionState({"inspection_finished"}) {
  }

 protected:
  /// Hold the mission idle for two seconds before completing inspection.
  std::optional<std::string> observe(std::chrono::steady_clock::duration elapsed) override {
    using namespace std::chrono_literals;
    if (elapsed < 2s) return std::nullopt;
    return "inspection_finished";
  }
};

}  // namespace openmower_mission

PLUGINLIB_EXPORT_CLASS(openmower_mission::IdleInspection, yasmin::State)
