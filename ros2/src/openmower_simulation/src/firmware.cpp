// Simulated V2 services use the same generated wire contracts as the physical board.
#include <stdint.h>

#include <service_ids.h>

#include <DiffDriveServiceBase.hpp>
#include <EmergencyServiceBase.hpp>
#include <GpsServiceBase.hpp>
#include <HighLevelServiceBase.hpp>
#include <ImuServiceBase.hpp>
#include <MetaServiceBase.hpp>
#include <MowerServiceBase.hpp>
#include <PowerServiceBase.hpp>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <string>
#include <string_view>
#include <vector>
#include <xbot-service/Io.hpp>
#include <xbot-service/portable/system.hpp>

#include "plant.hpp"

namespace {
using namespace xbot::service;
using xbot::datatypes::RpcStatus;
namespace ids = xbot::service_ids;
using openmower::sim::Clock;
using openmower::sim::Plant;

class Meta : public MetaServiceBase {
 public:
  Meta() : MetaServiceBase(ids::META) {
  }

 private:
  void text(uint16_t id, std::string_view value) {
    SendRpcResponse(id, RpcStatus::SUCCESS, value.data(), value.size());
  }
  void RPCGetFirmwareVersion(uint16_t id, char*, uint16_t*) override {
    text(id, "1.0.0-simulation");
  }
  void RPCGetRobotVariant(uint16_t id, char*, uint16_t*) override {
    text(id, "Simulation");
  }
  void RPCGetMajorVersion(uint16_t id) override {
    const uint16_t version = 1;
    SendRpcResponse(id, RpcStatus::SUCCESS, &version, sizeof(version));
  }
};
class Emergency : public EmergencyServiceBase {
 public:
  explicit Emergency(Plant& p) : EmergencyServiceBase(ids::EMERGENCY), plant_(p) {
  }

 private:
  void OnHighLevelEmergencyChanged(const uint16_t* value, uint32_t n) override {
    if (n == 2) plant_.heartbeat(value[0], value[1]);
  }
  void tick() {
    SendEmergencyReason(plant_.snapshot().reasons);
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Emergency, &Emergency::tick, this)};
};
class Drive : public DiffDriveServiceBase {
 public:
  explicit Drive(Plant& p) : DiffDriveServiceBase(ids::DIFF_DRIVE), plant_(p) {
  }

 private:
  void OnControlTwistChanged(const double* v, uint32_t n) override {
    if (n == 6) plant_.drive(v[0], v[5]);
  }
  void OnStop() override {
    plant_.drive(0., 0.);
  }
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    double v[6]{s.vx, 0, 0, 0, 0, s.wz};
    StartTransaction();
    SendLeftESCStatus(DriveEscStatus::OK);
    SendRightESCStatus(DriveEscStatus::OK);
    SendActualTwist(v, 6);
    CommitTransaction();
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 20'000, XBOT_FUNCTION_FOR_METHOD(Drive, &Drive::tick, this)};
};
class Blade : public MowerServiceBase {
 public:
  explicit Blade(Plant& p) : MowerServiceBase(ids::MOWER), plant_(p) {
  }

 private:
  void OnMowerSpeedChanged(const float& v) override {
    plant_.blade(std::abs(v) > 0.001f);
  }
  void OnStop() override {
    plant_.blade(false);
  }
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    StartTransaction();
    SendMowerStatus(MowerEscStatus::OK);
    SendRainDetected(s.rain);
    SendMowerRunning(std::abs(s.rpm) > 1);
    SendMowerMotorRPM(s.rpm);
    SendMowerMotorTemperature(25);
    SendMowerESCTemperature(30);
    SendMowerMotorCurrent(s.rpm > 10 ? 1. : 0.);
    CommitTransaction();
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000, XBOT_FUNCTION_FOR_METHOD(Blade, &Blade::tick, this)};
};
class Power : public PowerServiceBase {
 public:
  explicit Power(Plant& p) : PowerServiceBase(ids::POWER), plant_(p) {
  }

 private:
  void OnChargingAllowedChanged(const uint8_t& v) override {
    plant_.charging_allowed(v != 0);
  }
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    std::string_view state = s.charging ? "Charging" : "Idle";
    StartTransaction();
    SendChargeVoltage(s.contact ? 32. : 0.);
    SendChargeCurrent(s.charging ? 2. : 0.);
    SendBatteryVoltage(s.battery);
    SendChargerEnabled(s.charging);
    SendChargingStatus(state.data(), state.size());
    CommitTransaction();
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 100'000, XBOT_FUNCTION_FOR_METHOD(Power, &Power::tick, this)};
};
class Gyro : public ImuServiceBase {
 public:
  explicit Gyro(Plant& p) : ImuServiceBase(ids::IMU), plant_(p) {
  }

 private:
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    double axes[9]{0, 0, 9.81, 0, 0, s.wz, 0, 0, 0};
    SendAxes(axes, 9);
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 20'000, XBOT_FUNCTION_FOR_METHOD(Gyro, &Gyro::tick, this)};
};
class Gps : public GpsServiceBase {
 public:
  explicit Gps(Plant& p) : GpsServiceBase(ids::GPS), plant_(p) {
  }

 private:
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    const std::string_view quality = s.gps ? "FIX" : "FLOAT";
    double xyz[3]{s.x, s.y, 0.}, v[3]{s.vx * std::cos(s.yaw), s.vx * std::sin(s.yaw), 0.};
    // Simulates a receiver with an absolute heading measurement. Vehicle heading is wire-format ENU radians.
    double heading[3]{s.yaw, 0.03, s.gps ? 1. : 0.};
    StartTransaction();
    SendFixType(quality.data(), quality.size());
    SendPositionHorizontalAccuracy(s.gps ? 0.02 : 1.);
    SendPositionVerticalAccuracy(s.gps ? 0.03 : 1.);
    SendPosition(xyz, 3);
    SendMotionVectorENU(v, 3);
    SendVehicleHeadingAndAccuracy(heading, 3);
    CommitTransaction();
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 100'000, XBOT_FUNCTION_FOR_METHOD(Gps, &Gps::tick, this)};
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("simulated_firmware");
  const auto backend = node->declare_parameter("plant_backend", std::string{"fast"});
  if (backend != "fast" && backend != "gazebo") throw std::invalid_argument("plant_backend must be fast or gazebo");
  const bool external = backend == "gazebo";
  const auto bind = node->declare_parameter("bind_ip", std::string{"127.0.0.1"});
  Plant plant(external, node->declare_parameter("dock_x", 0.), node->declare_parameter("dock_y", 0.),
              node->declare_parameter("dock_yaw", 0.));
  const int wire_id = node->declare_parameter("wire_node_id", 13517);
  if (wire_id < 1 || wire_id > 65535) throw std::invalid_argument("wire_node_id must be in [1,65535]");
  xbot::service::system::initSystem(static_cast<uint32_t>(wire_id));
  if (!Io::start(bind.c_str())) throw std::runtime_error("Could not start the simulated xbot endpoint");
  Meta meta;
  Emergency emergency(plant);
  Drive drive(plant);
  Blade blade(plant);
  Power power(plant);
  Gyro gyro(plant);
  Gps gps(plant);
  HighLevelServiceBase panel(ids::HIGH_LEVEL);
  meta.start();
  emergency.start();
  drive.start();
  blade.start();
  power.start();
  gyro.start();
  gps.start();
  panel.start();

  using geometry_msgs::msg::Twist;
  using nav_msgs::msg::Odometry;
  auto output = node->create_publisher<Twist>("simulation/drive", 1);
  auto truth = node->create_publisher<Odometry>("simulation/observed_odom", 1);
  auto stamp = [](const builtin_interfaces::msg::Time& value) {
    return static_cast<int64_t>(value.sec) * 1'000'000'000 + value.nanosec;
  };
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock;
  if (external) {
    clock = node->create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::ClockQoS(), [&](const rosgraph_msgs::msg::Clock& m) { plant.observe_clock(stamp(m.clock)); });
  }
  auto observe = node->create_subscription<Odometry>("simulation/pose_sensor", 10, [&](const Odometry& m) {
    const auto& p = m.pose.pose;
    const auto& q = p.orientation;
    plant.observe_pose(p.position.x, p.position.y,
                       std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                       stamp(m.header.stamp));
  });
  auto wheels = node->create_subscription<Odometry>("simulation/odom", 10, [&](const Odometry& m) {
    plant.observe_wheels(m.twist.twist.linear.x, m.twist.twist.angular.z, stamp(m.header.stamp));
  });
  using Contacts = ros_gz_interfaces::msg::Contacts;
  auto contact = node->create_subscription<Contacts>("simulation/contacts", 10, [&](const Contacts& msg) {
    bool touching = std::any_of(msg.contacts.begin(), msg.contacts.end(), [](const auto& hit) {
      return hit.collision1.name.find("charge_plate") != std::string::npos ||
             hit.collision2.name.find("charge_plate") != std::string::npos;
    });
    plant.contact(touching, stamp(msg.header.stamp));
  });
  using Toggle = std_srvs::srv::SetBool;
  using Setter = void (Plant::*)(bool);
  std::vector<rclcpp::Service<Toggle>::SharedPtr> faults;
  auto add_fault = [&](std::string topic, Setter setter) {
    faults.push_back(node->create_service<Toggle>(
        "simulation/" + topic, [&plant, setter](const Toggle::Request::SharedPtr req, Toggle::Response::SharedPtr res) {
          (plant.*setter)(req->data);
          res->success = true;
        }));
  };
  add_fault("stop", &Plant::stop);
  add_fault("gps_good", &Plant::gps);
  add_fault("rain", &Plant::rain);
  add_fault("blade_stall", &Plant::stall);
  add_fault("stuck", &Plant::wheels_stuck);
  add_fault("low_battery", &Plant::low_battery);
  int64_t published_physics_stamp = 0;
  auto timer = node->create_wall_timer(std::chrono::milliseconds(20), [&] {
    const auto target = plant.step(0.02, Clock::now());
    if (external) {
      Twist t;
      t.linear.x = target.vx;
      t.angular.z = target.wz;
      output->publish(t);
    }
    const auto s = plant.snapshot();
    if (external && (!s.live || s.physics_stamp == published_physics_stamp)) return;
    published_physics_stamp = s.physics_stamp;
    Odometry m;
    m.header.frame_id = "simulation_world";
    m.child_frame_id = "simulation_chassis";
    m.header.stamp = external ? rclcpp::Time(s.physics_stamp) : node->now();
    m.pose.pose.position.x = s.x;
    m.pose.pose.position.y = s.y;
    m.pose.pose.orientation.z = std::sin(s.yaw / 2);
    m.pose.pose.orientation.w = std::cos(s.yaw / 2);
    m.twist.twist.linear.x = s.vx;
    m.twist.twist.angular.z = s.wz;
    truth->publish(m);
  });
  rclcpp::spin(node);
  // xbot back-end services own process-lifetime worker threads. End the emulator
  // atomically before their objects can be destroyed while a tick is running.
  std::_Exit(0);
}
