#pragma once

#include <vector>

#include "openmower_mission/progress.hpp"

namespace openmower_mission {

struct UndockPose {
  Point position;
  double heading;
};

/// Sample reverse travel in metres, followed by a fixed turn or arc through the given angle in radians.
std::vector<UndockPose> undock_trajectory(UndockPose start, double straight_distance, double angled_distance,
                                          double angle, bool curve);

}  // namespace openmower_mission
