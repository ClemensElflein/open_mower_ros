#pragma once

#include <vector>

#include "openmower_mission/progress.hpp"

namespace openmower_mission {

struct UndockPose {
  Point position;
  double heading;
};

std::vector<UndockPose> undock_trajectory(UndockPose start, double straight_distance, double angled_distance,
                                          double angle, bool curve);

}  // namespace openmower_mission
