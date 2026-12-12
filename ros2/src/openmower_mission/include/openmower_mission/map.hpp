#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <nlohmann/json.hpp>
#include <openmower_interfaces/action/plan_coverage.hpp>
#include <optional>
#include <string>
#include <vector>

namespace openmower_mission {

using Coverage = openmower_interfaces::action::PlanCoverage;
using Json = nlohmann::ordered_json;

struct Dock {
  geometry_msgs::msg::Pose station;
  geometry_msgs::msg::Pose approach;
};

class Map {
 public:
  /// Represent an unloaded map with an empty revision.
  Map() = default;
  /// Validate map geometry and select a dock, deriving its approach from distance in metres if omitted.
  Map(std::string revision, const std::string& data, double approach_distance);
  /// Read the revision used to match jobs, plans and map edits.
  const std::string& revision() const {
    return revision_;
  }
  /// Borrow the selected station and its aligned approach pose, if configured.
  const std::optional<Dock>& dock() const {
    return dock_;
  }
  /// List active mowable area IDs in map order.
  const std::vector<std::string>& areas() const {
    return areas_;
  }
  /// Combine the area outline, obstacles, local settings and angle offset in radians into a plan request.
  Coverage::Goal coverage(const std::string& area_id, Coverage::Goal settings, double angle, bool absolute_angle) const;
  /// Copy the entire vector map into an editable recording draft.
  Json edit() const {
    return data_;
  }

 private:
  std::string revision_;
  Json data_;
  std::optional<Dock> dock_;
  std::vector<std::string> areas_;
};

/// Extract planar yaw in radians from a pose quaternion.
double yaw(const geometry_msgs::msg::Pose& pose);
/// Replace orientation with a pure yaw rotation given in radians.
void set_yaw(geometry_msgs::msg::Pose& pose, double heading);

}  // namespace openmower_mission
