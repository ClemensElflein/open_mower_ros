#include "openmower_mission/undock.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace openmower_mission {

std::vector<UndockPose> undock_trajectory(UndockPose start, double straight_distance, double angled_distance,
                                          double angle, bool curve) {
  if (!std::isfinite(start.position.x) || !std::isfinite(start.position.y) || !std::isfinite(start.heading) ||
      !std::isfinite(straight_distance) || !std::isfinite(angled_distance) || !std::isfinite(angle) ||
      straight_distance < 0 || angled_distance < 0 || straight_distance + angled_distance < 0.1 ||
      straight_distance + angled_distance > 200.0 || std::abs(angle) > std::numbers::pi / 2.) {
    throw std::invalid_argument("Invalid undock geometry");
  }
  std::vector<UndockPose> path{start};
  auto append = [&](double length, double rotation, bool arc) {
    if (length == 0) return;
    const auto steps = std::max(2, static_cast<int>(std::ceil(length / 0.1)));
    const auto base = path.back().position;
    for (int step = 1; step <= steps; ++step) {
      const auto fraction = static_cast<double>(step) / steps;
      const auto heading = start.heading + (arc ? rotation * fraction : rotation);
      auto position = base;
      if (arc && std::abs(rotation) > 1e-6) {
        // The mower travels backwards, so displacement opposes the heading tangent.
        const auto radius = length / rotation;
        position.x -= radius * (std::sin(heading) - std::sin(start.heading));
        position.y += radius * (std::cos(heading) - std::cos(start.heading));
      } else {
        position.x -= length * fraction * std::cos(heading);
        position.y -= length * fraction * std::sin(heading);
      }
      path.push_back({position, heading});
    }
  };
  append(straight_distance, 0., false);
  append(angled_distance, angle, curve);
  return path;
}

}  // namespace openmower_mission
