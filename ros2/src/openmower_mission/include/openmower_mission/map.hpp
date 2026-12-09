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
  Map() = default;
  Map(std::string revision, const std::string& data, double approach_distance);
  const std::string& revision() const {
    return revision_;
  }
  const std::optional<Dock>& dock() const {
    return dock_;
  }
  const std::vector<std::string>& areas() const {
    return areas_;
  }
  Coverage::Goal coverage(const std::string& area_id, Coverage::Goal settings, double angle, bool absolute_angle) const;
  Json edit() const {
    return data_;
  }

 private:
  std::string revision_;
  Json data_;
  std::optional<Dock> dock_;
  std::vector<std::string> areas_;
};

double yaw(const geometry_msgs::msg::Pose& pose);
void set_yaw(geometry_msgs::msg::Pose& pose, double heading);

}  // namespace openmower_mission
