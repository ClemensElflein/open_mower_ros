#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace openmower_navigation {

class OutlineApproachLayer final : public nav2_costmap_2d::Layer
{
public:
  /// Subscribe to recent, ordered approach requests and advertise placement acknowledgements.
  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) throw std::runtime_error("Outline approach layer lost its costmap node");
    applied_ = node->create_publisher<Pose>(joinWithParentNamespace("mission/outline_approach_applied"), rclcpp::QoS(1));
    request_ = node->create_subscription<Pose>(
      joinWithParentNamespace("mission/outline_approach"),
      [this](const Pose & pose) {
        const auto clock = node_.lock();
        if (!clock) return;
        const auto age = (clock->now() - rclcpp::Time(pose.header.stamp)).seconds();
        if (age < -0.10 || age > 0.6) return;
        std::lock_guard lock(mutex_);
        if (pending_ && rclcpp::Time(pose.header.stamp) <= rclcpp::Time(pending_->header.stamp)) return;
        pending_ = pose;
        received_ = Clock::now();
      }, rclcpp::QoS(1), callback_group_);
    current_ = true;
    enabled_ = true;
  }

  /// Enable the lifecycle publisher for applied obstacle poses.
  void activate() override {applied_->on_activate();}
  /// Suspend publication of placement acknowledgements.
  void deactivate() override {applied_->on_deactivate();}

  /// Keep generic costmap clearing from removing the mission's approach constraint.
  bool isClearable() override {return false;}

  /// Discard the pending placement and mark the layer current.
  void reset() override
  {
    std::lock_guard lock(mutex_);
    pending_.reset();
    current_ = true;
  }

  /// Include both footprints in the update region and expire stale or invalid placements.
  void updateBounds(double, double, double, double * min_x, double * min_y,
                    double * max_x, double * max_y) override
  {
    const auto include = [&](const Placement & placement) {
      // Use a conservative axis-aligned box for the old and current rotated footprints.
      const double bounds = 2.0 * placement.radius + 1.0;
      const auto & point = placement.pose.pose.position;
      *min_x = std::min(*min_x, point.x - bounds);
      *min_y = std::min(*min_y, point.y - bounds);
      *max_x = std::max(*max_x, point.x + bounds);
      *max_y = std::max(*max_y, point.y + bounds);
    };
    if (active_) include(*active_);
    std::lock_guard lock(mutex_);
    active_.reset();
    if (!pending_ || pending_->header.frame_id != layered_costmap_->getGlobalFrameID() ||
      Clock::now() - received_ > std::chrono::milliseconds(600))
    {
      return;
    }
    const auto & pose = pending_->pose;
    const auto & q = pose.orientation;
    if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
      std::abs(std::hypot(q.w, q.z) - 1.0) > 0.01 || q.x != 0. || q.y != 0. ||
      !std::isfinite(q.w) || !std::isfinite(q.z))
    {
      return;
    }
    const double yaw = std::atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z);
    double radius = 0.0;
    for (const auto & vertex : getFootprint()) radius = std::max(radius, std::hypot(vertex.x, vertex.y));
    if (radius <= 0.0) return;
    active_ = Placement{*pending_, std::cos(yaw), std::sin(yaw), radius + 0.15};
    include(*active_);
  }

  /// Mark lethal cells around the approach while leaving rear access open, then acknowledge placement.
  void updateCosts(nav2_costmap_2d::Costmap2D & map, int min_i, int min_j,
                   int max_i, int max_j) override
  {
    if (!active_) return;
    const auto & [pose, cosine, sine, radius] = *active_;
    const auto & position = pose.pose.position;
    int first_i, first_j, last_i, last_j;
    const double bounds = 2.0 * radius + 1.0;
    map.worldToMapEnforceBounds(position.x - bounds, position.y - bounds, first_i, first_j);
    map.worldToMapEnforceBounds(position.x + bounds, position.y + bounds, last_i, last_j);
    bool drawn = false;
    for (int j = std::max(min_j, first_j); j < std::min(max_j, last_j + 1); ++j) {
      for (int i = std::max(min_i, first_i); i < std::min(max_i, last_i + 1); ++i) {
        double x, y;
        map.mapToWorld(i, j, x, y);
        const double dx = x - position.x;
        const double dy = y - position.y;
        const double forward = dx * cosine + dy * sine;
        const double lateral = std::abs(-dx * sine + dy * cosine);
        // Keep the side opposite the direction of travel open. Leave the
        // padded footprint, and the planner's goal tolerance, around the goal.
        if (forward >= -0.05 && forward <= radius + 0.3 && lateral <= radius + 0.3 &&
          (forward >= radius || lateral >= radius))
        {
          map.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
          drawn = true;
        }
      }
    }
    if (drawn) applied_->publish(pose);
  }

private:
  using Pose = geometry_msgs::msg::PoseStamped;
  using Clock = std::chrono::steady_clock;

  struct Placement
  {
    Pose pose;
    double cosine;
    double sine;
    double radius;
  };

  std::mutex mutex_;
  std::optional<Pose> pending_;
  Clock::time_point received_{};
  std::optional<Placement> active_;
  rclcpp_lifecycle::LifecyclePublisher<Pose>::SharedPtr applied_;
  rclcpp::Subscription<Pose>::SharedPtr request_;
};

}  // namespace openmower_navigation

PLUGINLIB_EXPORT_CLASS(openmower_navigation::OutlineApproachLayer, nav2_costmap_2d::Layer)
