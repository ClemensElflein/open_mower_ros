// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include "openmower_interfaces/msg/hardware_status.hpp"
#include "openmower_navigation/charge_observation.hpp"
#include "opennav_docking_core/charging_dock.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace openmower_navigation
{
class MowerChargingDock : public opennav_docking_core::ChargingDock
{
  using HardwareStatus = openmower_interfaces::msg::HardwareStatus;
  using Pose = geometry_msgs::msg::Pose;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using Clock = ChargeObservation::Clock;

public:
  /// Validate forward docking parameters and subscribe to session-scoped hardware feedback.
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent, const std::string & name,
    nav2::TransformBuffer::SharedPtr) override
  {
    auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("Docking node unavailable");
    }
    name_ = name;
    dock_direction_ = opennav_docking_core::DockDirection::FORWARD;
    const auto topic = node->declare_or_get_parameter<std::string>(
      name + ".hardware_status_topic", "hardware/status");
    const double timeout = node->declare_or_get_parameter(name + ".feedback_timeout_s", 0.5);
    const double settle = node->declare_or_get_parameter(name + ".charging_settle_s", 0.4);
    staging_distance_ = node->declare_or_get_parameter(name + ".staging_distance", 1.0);
    allow_energized_undock_ = node->declare_or_get_parameter(name + ".allow_energized_undock", false);
    if (!std::isfinite(settle) || settle < 0.0 || !std::isfinite(timeout) || timeout <= 0.0 ||
      !std::isfinite(staging_distance_) || staging_distance_ <= 0.0)
    {
      throw std::invalid_argument("Invalid mower docking timing or staging distance");
    }
    std::lock_guard lock(mutex_);
    observation_.emplace(ChargeObservation::Seconds(timeout), ChargeObservation::Seconds(settle));
    status_ = node->create_subscription<HardwareStatus>(
      topic, [this](const HardwareStatus & status) {
        std::lock_guard lock(mutex_);
        if (observation_) {
          observation_->update(
            Clock::now(), status.session_id, status.online, status.dock_contact, status.charging);
        }
      }, rclcpp::SensorDataQoS());
  }

  /// Release the status subscription and discard contact and approach state.
  void cleanup() override
  {
    status_.reset();
    std::lock_guard lock(mutex_);
    observation_.reset();
    approaching_ = false;
  }
  /// Keep the configured subscription active across lifecycle activation.
  void activate() override {}
  /// End contact detection when the plugin is deactivated.
  void deactivate() override {stopDetectionProcess();}

  /// Offset the staging pose backwards along the dock axis by the configured distance.
  PoseStamped getStagingPose(const Pose & pose, const std::string & frame) override
  {
    PoseStamped staging;
    staging.header.frame_id = frame;
    staging.pose = pose;
    const double yaw = tf2::getYaw(pose.orientation);
    staging.pose.position.x -= staging_distance_ * std::cos(yaw);
    staging.pose.position.y -= staging_distance_ * std::sin(yaw);
    return staging;
  }

  /// Accept Nav2's framed pose unchanged only while hardware feedback is fresh.
  bool getRefinedPose(PoseStamped & pose, std::string) override
  {
    // Nav2 initializes this pose in its fixed odom frame after staging.
    std::lock_guard lock(mutex_);
    return observation_ && observation_->fresh(Clock::now()) && !pose.header.frame_id.empty();
  }

  /// Report fresh contact only during an active approach.
  bool isDocked() override
  {
    std::lock_guard lock(mutex_);
    // Nav2's pre-staging check treats isDocked() as complete. During ingress
    // it uses contact to stop motion, then separately waits for isCharging().
    return approaching_ && observation_ && observation_->contact(Clock::now());
  }

  /// Check for settled charging contact on the current session.
  bool isCharging() override
  {
    std::lock_guard lock(mutex_);
    return observation_ && observation_->charging(Clock::now());
  }

  /// Acknowledge the request on fresh feedback. This plugin sends no charger command.
  bool disableCharging() override
  {
    std::lock_guard lock(mutex_);
    return observation_ && observation_->fresh(Clock::now());
  }

  /// Check fresh charging state against the configured energized-undock policy.
  bool hasStoppedCharging() override
  {
    std::lock_guard lock(mutex_);
    const auto now = Clock::now();
    return observation_ && observation_->fresh(now) &&
           (allow_energized_undock_ || observation_->stopped_charging(now));
  }

  /// Begin approach detection only with fresh hardware feedback.
  bool startDetectionProcess() override
  {
    std::lock_guard lock(mutex_);
    approaching_ = observation_ && observation_->fresh(Clock::now());
    return approaching_;
  }

  /// Stop treating contact as completion of an approach.
  bool stopDetectionProcess() override
  {
    std::lock_guard lock(mutex_);
    approaching_ = false;
    return true;
  }

private:
  std::mutex mutex_;
  bool approaching_{false};
  bool allow_energized_undock_{false};
  double staging_distance_{1.0};
  std::optional<ChargeObservation> observation_;
  rclcpp::Subscription<HardwareStatus>::SharedPtr status_;
};
}  // namespace openmower_navigation

PLUGINLIB_EXPORT_CLASS(openmower_navigation::MowerChargingDock, opennav_docking_core::ChargingDock)
