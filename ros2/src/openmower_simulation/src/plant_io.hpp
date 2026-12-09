#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "plant.hpp"

namespace openmower::sim {

// Both firmware emulators connect to the same physical observations and operator controls.
class PlantIO {
 public:
  PlantIO(rclcpp::Node& node, Plant& plant);
  ~PlantIO();
  void publish(const Target& target, const Observation& sample);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace openmower::sim
