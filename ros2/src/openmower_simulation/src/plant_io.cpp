#include "plant_io.hpp"

#include <algorithm>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <openmower_interfaces/srv/displace_simulation.hpp>
#include <openmower_interfaces/srv/set_simulation_voltage.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <ros_gz_interfaces/srv/set_entity_pose.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/bool.hpp>
#include <stdexcept>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vector>

namespace openmower::sim {
namespace {
using Odometry = nav_msgs::msg::Odometry;
using Twist = geometry_msgs::msg::Twist;
using Contacts = ros_gz_interfaces::msg::Contacts;
using SimClock = rosgraph_msgs::msg::Clock;
using Toggle = std_srvs::srv::SetBool;
using Dock = std_srvs::srv::Trigger;
using Voltage = openmower_interfaces::srv::SetSimulationVoltage;
using Displace = openmower_interfaces::srv::DisplaceSimulation;
using SetPose = ros_gz_interfaces::srv::SetEntityPose;

/// Convert a simulation timestamp to signed nanoseconds.
int64_t stamp(const builtin_interfaces::msg::Time& value) {
  return rclcpp::Time(value).nanoseconds();
}
}  // namespace

Plant plant_from_parameters(rclcpp::Node& node) {
  const auto backend = node.declare_parameter("plant_backend", std::string{"fast"});
  if (backend != "fast" && backend != "gazebo") throw std::invalid_argument("plant_backend must be fast or gazebo");
  const Placement dock{
      node.declare_parameter("dock_x", 0.), node.declare_parameter("dock_y", 0.), node.declare_parameter("dock_yaw", 0.)};
  const auto pose = node.declare_parameter("initial_pose", std::vector<double>{});
  if (!pose.empty() && (pose.size() != 3 ||
                        !std::all_of(pose.begin(), pose.end(), [](double value) { return std::isfinite(value); }))) {
    throw std::invalid_argument("initial_pose must contain finite [x, y, yaw] in meters and radians");
  }
  const bool external = backend == "gazebo";
  // Gazebo owns its starting pose through the world SDF and supplies live observations.
  const Placement initial = external || pose.empty() ? dock : Placement{pose[0], pose[1], pose[2]};
  return Plant(external, dock, initial);
}

class PlantIO::Impl {
 public:
  /// Connect the plant to fault and placement services and optional Gazebo sensor streams.
  Impl(rclcpp::Node& node, Plant& plant) : node_(node), plant_(plant) {
    truth_ = node_.create_publisher<Odometry>("simulation/observed_odom", 10);
    movement_ = node_.create_publisher<std_msgs::msg::Bool>(
        "simulation/movement_allowed", rclcpp::QoS(1).transient_local());
    report_movement(true);
    toggle("stop", &Plant::stop);
    toggle("gps_good", &Plant::gps);
    toggle("rain", &Plant::rain);
    toggle("blade_stall", &Plant::stall);
    toggle("low_battery", &Plant::low_battery);
    faults_.push_back(node_.create_service<Toggle>("simulation/stuck",
        [this](const Toggle::Request::SharedPtr req, Toggle::Response::SharedPtr res) {
          plant_.wheels_stuck(req->data);
          report_movement(!req->data);
          res->success = true;
        }));
    voltage_ = node_.create_service<Voltage>("simulation/set_battery_voltage",
        [this](const Voltage::Request::SharedPtr req, Voltage::Response::SharedPtr res) {
          res->success = plant_.set_voltage(req->voltage);
          if (!res->success) res->message = "Supply a finite simulated pack voltage from 0 to 100 V.";
        });
    dock_ = node_.create_service<Dock>("simulation/move_to_dock",
        [this](const Dock::Request::SharedPtr, Dock::Response::SharedPtr res) {
          res->success = place(plant_.dock(), res->message);
        });
    displace_ = node_.create_service<Displace>("simulation/displace",
        [this](const Displace::Request::SharedPtr req, Displace::Response::SharedPtr res) {
          const auto sample = plant_.snapshot();
          if (!sample.live) {
            res->message = "Wait for a current simulated chassis pose.";
            return;
          }
          res->success = place({sample.x + req->dx, sample.y + req->dy, sample.yaw + req->dheading},
                               res->message);
        });
    if (!plant.external()) return;
    // The operator's placement service waits for the separate Gazebo bridge.
    // Give that client's response its own group outside the firmware executor.
    placement_group_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    placement_executor_.add_callback_group(placement_group_, node_.get_node_base_interface());
    gazebo_ = node_.create_client<SetPose>("/world/mower_yard/set_pose", rclcpp::ServicesQoS(), placement_group_);
    drive_ = node_.create_publisher<Twist>("simulation/drive", 1);
    clock_ = node_.create_subscription<SimClock>("/clock", rclcpp::ClockQoS(),
        [this](const SimClock& msg) { plant_.observe_clock(stamp(msg.clock)); });
    pose_ = node_.create_subscription<Odometry>("simulation/pose_sensor", 10, [this](const Odometry& m) {
      const auto& p = m.pose.pose;
      const auto& q = p.orientation;
      plant_.observe_pose(p.position.x, p.position.y,
                          std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                          stamp(m.header.stamp), Clock::now(),
                          {m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z});
    });
    wheels_ = node_.create_subscription<Odometry>("simulation/odom", 10, [this](const Odometry& m) {
      plant_.observe_wheels(m.twist.twist.linear.x, m.twist.twist.angular.z, stamp(m.header.stamp));
    });
    contacts_ = node_.create_subscription<Contacts>("simulation/contacts", 10, [this](const Contacts& m) {
      const bool touching = std::any_of(m.contacts.begin(), m.contacts.end(), [](const auto& hit) {
        return hit.collision1.name.find("charge_plate") != std::string::npos ||
               hit.collision2.name.find("charge_plate") != std::string::npos;
      });
      plant_.contact(touching, stamp(m.header.stamp));
    });
  }

  /// Forward Gazebo demand and publish observed chassis motion once per live physics sample.
  void publish(const Target& target, const Observation& sample) {
    if (drive_) {
      Twist command;
      command.linear.x = target.vx;
      command.angular.z = target.wz;
      drive_->publish(command);
      if (!sample.live || sample.physics_stamp == last_stamp_) return;
      last_stamp_ = sample.physics_stamp;
    }
    Odometry m;
    m.header.frame_id = "simulation_world";
    m.child_frame_id = "simulation_chassis";
    m.header.stamp = drive_ ? rclcpp::Time(sample.physics_stamp) : node_.now();
    m.pose.pose.position.x = sample.x;
    m.pose.pose.position.y = sample.y;
    m.pose.pose.orientation.z = std::sin(sample.yaw / 2);
    m.pose.pose.orientation.w = std::cos(sample.yaw / 2);
    m.twist.twist.linear.x = sample.motion.forward;
    m.twist.twist.linear.y = sample.motion.lateral;
    m.twist.twist.angular.z = sample.motion.yaw_rate;
    truth_->publish(m);
  }

 private:
  /// Expose a boolean plant setting as a named ROS simulation service.
  void toggle(const std::string& name, void (Plant::*setter)(bool)) {
    faults_.push_back(node_.create_service<Toggle>("simulation/" + name,
        [this, setter](const Toggle::Request::SharedPtr req, Toggle::Response::SharedPtr res) {
          (plant_.*setter)(req->data);
          res->success = true;
        }));
  }
  /// Publish the retained movement permission associated with the simulated stuck state.
  void report_movement(bool allowed) {
    std_msgs::msg::Bool msg;
    msg.data = allowed;
    movement_->publish(msg);
  }
  /// Validate the pose and move the internal model or await a bounded Gazebo acknowledgement.
  bool place(const Placement& target, std::string& message) {
    if (!(std::isfinite(target.x) && std::isfinite(target.y) && std::isfinite(target.yaw))) {
      message = "Use finite coordinates in metres and a heading in radians.";
      return false;
    }
    if (!gazebo_) {
      plant_.place(target);
      return true;
    }
    if (gazebo_->service_is_ready()) {
      auto req = std::make_shared<SetPose::Request>();
      req->entity.name = "mower";
      req->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
      req->pose.position.x = target.x;
      req->pose.position.y = target.y;
      req->pose.orientation.w = std::cos(target.yaw / 2);
      req->pose.orientation.z = std::sin(target.yaw / 2);
      auto reply = gazebo_->async_send_request(req);
      if (placement_executor_.spin_until_future_complete(reply, std::chrono::milliseconds(500)) ==
          rclcpp::FutureReturnCode::SUCCESS) {
        if (reply.get()->success) return true;
      } else {
        gazebo_->remove_pending_request(reply);
      }
    }
    message = "Gazebo did not acknowledge placement in the mower world.";
    return false;
  }

  rclcpp::Node& node_;
  Plant& plant_;
  rclcpp::CallbackGroup::SharedPtr placement_group_;
  rclcpp::executors::SingleThreadedExecutor placement_executor_;
  rclcpp::Client<SetPose>::SharedPtr gazebo_;
  int64_t last_stamp_{};
  rclcpp::Publisher<Odometry>::SharedPtr truth_;
  rclcpp::Publisher<Twist>::SharedPtr drive_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr movement_;
  rclcpp::Subscription<SimClock>::SharedPtr clock_;
  rclcpp::Subscription<Odometry>::SharedPtr pose_, wheels_;
  rclcpp::Subscription<Contacts>::SharedPtr contacts_;
  std::vector<rclcpp::Service<Toggle>::SharedPtr> faults_;
  rclcpp::Service<Voltage>::SharedPtr voltage_;
  rclcpp::Service<Dock>::SharedPtr dock_;
  rclcpp::Service<Displace>::SharedPtr displace_;
};

PlantIO::PlantIO(rclcpp::Node& node, Plant& plant) : impl_(std::make_unique<Impl>(node, plant)) {}
PlantIO::~PlantIO() = default;
void PlantIO::publish(const Target& target, const Observation& sample) { impl_->publish(target, sample); }
}  // namespace openmower::sim
