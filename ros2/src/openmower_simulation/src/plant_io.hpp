#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "plant.hpp"

namespace openmower::sim {

/// Build a plant from backend and dock settings, applying the optional internal starting pose.
Plant plant_from_parameters(rclcpp::Node& node);

// Both firmware emulators connect to the same physical observations and operator controls.
class PlantIO {
 public:
  /// Connect ROS observations and simulator controls to a plant that outlives this adapter.
  PlantIO(rclcpp::Node& node, Plant& plant);
  /// Release the simulation endpoints and placement executor.
  ~PlantIO();
  /// Send backend drive demand and publish observed chassis odometry.
  void publish(const Target& target, const Observation& sample);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace openmower::sim
