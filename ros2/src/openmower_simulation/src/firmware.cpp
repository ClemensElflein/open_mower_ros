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
#include <atomic>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <string>
#include <string_view>
#include <vector>
#include <xbot-service/Io.hpp>
#include <xbot-service/portable/system.hpp>

#include "plant_io.hpp"

namespace {
using namespace xbot::service;
using xbot::datatypes::RpcStatus;
namespace ids = xbot::service_ids;
using openmower::sim::Clock;
using openmower::sim::Plant;

class Meta : public MetaServiceBase {
 public:
  /// Register the simulated V2 metadata service.
  Meta() : MetaServiceBase(ids::META) {
  }

 private:
  /// Complete a metadata RPC with a length-delimited string.
  void text(uint16_t id, std::string_view value) {
    SendRpcResponse(id, RpcStatus::SUCCESS, value.data(), value.size());
  }
  /// Identify the simulator's raw wheel feedback convention to the host.
  void RPCGetFirmwareVersion(uint16_t id, char*, uint16_t*) override {
    text(id, "1.1.0-simulation");
  }
  /// Report the Simulation robot variant.
  void RPCGetRobotVariant(uint16_t id, char*, uint16_t*) override {
    text(id, "Simulation");
  }
  /// Return the supported wire protocol major version.
  void RPCGetMajorVersion(uint16_t id) override {
    const uint16_t version = 1;
    SendRpcResponse(id, RpcStatus::SUCCESS, &version, sizeof(version));
  }
};
class Emergency : public EmergencyServiceBase {
 public:
  /// Connect emergency requests to the plant watchdog and latch.
  explicit Emergency(Plant& p) : EmergencyServiceBase(ids::EMERGENCY), plant_(p) {
  }

 private:
  /// Apply a complete pair of emergency add and clear masks.
  void OnHighLevelEmergencyChanged(const uint16_t* value, uint32_t n) override {
    if (n == 2) plant_.heartbeat(value[0], value[1]);
  }
  /// Report the plant's current latch, stop and heartbeat reasons.
  void tick() {
    SendEmergencyReason(plant_.snapshot().reasons);
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Emergency, &Emergency::tick, this)};
};
class Drive : public DiffDriveServiceBase {
 public:
  /// Bind the simulated differential drive service to the plant.
  explicit Drive(Plant& p) : DiffDriveServiceBase(ids::DIFF_DRIVE), plant_(p) {
  }

 private:
  /// Forward the planar components of a complete six-axis command.
  void OnControlTwistChanged(const double* v, uint32_t n) override {
    if (n == 6) plant_.drive(v[0], v[5]);
  }
  /// Request zero drive velocity when the service stops.
  void OnStop() override {
    plant_.drive(0., 0.);
  }
  /// Publish live wheel feedback using the V2 half-speed-difference convention.
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    // The V2 board reports half the right-minus-left linear wheel speed.
    double v[6]{s.wheel_vx, 0, 0, 0, 0, s.wheel_wz * WheelDistance.value / 2.0};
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
  /// Connect mower commands and feedback to the simulated rotor.
  explicit Blade(Plant& p) : MowerServiceBase(ids::MOWER), plant_(p) {
  }

 private:
  /// Pass signed duty demand to the plant's blade watchdog.
  void OnMowerSpeedChanged(const float& v) override {
    plant_.blade(v);
  }
  /// Drop blade demand on service shutdown.
  void OnStop() override {
    plant_.blade(0.0);
  }
  /// Publish only recent rotor measurements with rain and controller telemetry.
  void tick() {
    const auto s = plant_.snapshot();
    // The host treats a simulated RPM report as at most 100 ms old.
    if (!s.live || Clock::now() - s.blade_sample_time >= std::chrono::milliseconds(100)) return;
    StartTransaction();
    SendMowerStatus(MowerEscStatus::OK);
    SendRainDetected(s.rain);
    SendMowerRunning(std::abs(s.rpm) > 1);
    SendMowerMotorRPM(s.rpm);
    SendMowerMotorTemperature(25);
    SendMowerESCTemperature(30);
    SendMowerMotorCurrent(std::abs(s.rpm) > 10 ? 1. : 0.);
    CommitTransaction();
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000, XBOT_FUNCTION_FOR_METHOD(Blade, &Blade::tick, this)};
};
class Power : public PowerServiceBase {
 public:
  /// Attach the power service to simulated contact and battery state.
  explicit Power(Plant& p) : PowerServiceBase(ids::POWER), plant_(p) {
  }
  /// Toggle the charger communication fault independently of board measurements.
  void set_comms_error(bool failed) { comms_error_.store(failed); }

 private:
  /// Propagate charger enable requests to the plant.
  void OnChargingAllowedChanged(const uint8_t& v) override {
    plant_.charging_allowed(v != 0);
  }
  /// Report charging state and simulate independent board readings during charger faults.
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    const bool fault = comms_error_.load();
    std::string_view state = fault ? "Comms Error" : s.charging ? "Charging" : "Idle";
    StartTransaction();
    SendChargeVoltage(s.contact ? 32. : 0.);
    SendChargeCurrent(s.charging ? 2. : 0.);
    SendBatteryVoltage(s.battery);
    SendChargerEnabled(s.charging);
    SendChargingStatus(state.data(), state.size());
    if (fault) {
      // The pinned service retains charger fields on failure and keeps
      // sending the independent measurements from the board.
      SendBatteryVoltageADC(s.battery);
      SendDCDCInputCurrent(0.35F);
    }
    CommitTransaction();
  }
  Plant& plant_;
  std::atomic<bool> comms_error_{};
  ManagedSchedule schedule_{scheduler_, IsRunning(), 100'000, XBOT_FUNCTION_FOR_METHOD(Power, &Power::tick, this)};
};
class Gyro : public ImuServiceBase {
 public:
  /// Connect the IMU service to simulated chassis motion.
  explicit Gyro(Plant& p) : ImuServiceBase(ids::IMU), plant_(p) {
  }

 private:
  /// Report gravity and measured chassis yaw rate while physics data is live.
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    double axes[9]{0, 0, 9.81, 0, 0, s.motion.yaw_rate, 0, 0, 0};
    SendAxes(axes, 9);
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 20'000, XBOT_FUNCTION_FOR_METHOD(Gyro, &Gyro::tick, this)};
};
class Gps : public GpsServiceBase {
 public:
  /// Optionally require incoming correction data before reporting a fixed position.
  Gps(Plant& plant, bool require_rtcm)
      : GpsServiceBase(ids::GPS), plant_(plant), corrected_(!require_rtcm) {}

 private:
  /// Mark the simulated receiver corrected on receipt of an RTCM preamble and header.
  void OnRTCMChanged(const uint8_t* data, uint32_t length) override {
    if (length >= 3 && data[0] == 0xd3) corrected_ = true;
  }
  /// Publish position and ENU chassis motion with protocol-specific fix and heading fields.
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    const bool nmea = Protocol.valid && Protocol.value == ProtocolType::NMEA;
    const bool fixed = s.gps && corrected_;
    const std::string_view quality = !s.gps ? (nmea ? "NONE" : "FLOAT") : fixed ? "FIX" : "";
    double xyz[3]{s.x, s.y, 0.};
    const double cos_yaw = std::cos(s.yaw), sin_yaw = std::sin(s.yaw);
    double v[3]{s.motion.forward * cos_yaw - s.motion.lateral * sin_yaw,
                s.motion.forward * sin_yaw + s.motion.lateral * cos_yaw, 0.};
    // Simulates a receiver with an absolute heading measurement. Vehicle heading is wire-format ENU radians.
    double heading[3]{s.yaw, 0.03, fixed ? 1. : 0.};
    StartTransaction();
    if (!quality.empty()) SendFixType(quality.data(), quality.size());
    SendPositionHorizontalAccuracy(fixed ? 0.02 : 1.);
    SendPositionVerticalAccuracy(fixed ? 0.03 : 1.);
    SendPosition(xyz, 3);
    SendMotionVectorENU(v, 3);
    if (!nmea) SendVehicleHeadingAndAccuracy(heading, 3);
    CommitTransaction();
  }
  Plant& plant_;
  std::atomic<bool> corrected_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 100'000, XBOT_FUNCTION_FOR_METHOD(Gps, &Gps::tick, this)};
};
}  // namespace

/// Run simulated V2 services and advance the configured plant alongside ROS callbacks.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("simulated_firmware");
  const auto bind = node->declare_parameter("bind_ip", std::string{"127.0.0.1"});
  auto plant = openmower::sim::plant_from_parameters(*node);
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
  Gps gps(plant, node->declare_parameter("gps_requires_rtcm", false));
  HighLevelServiceBase panel(ids::HIGH_LEVEL);
  meta.start();
  emergency.start();
  drive.start();
  blade.start();
  power.start();
  gyro.start();
  gps.start();
  panel.start();

  openmower::sim::PlantIO io(*node, plant);
  using Toggle = std_srvs::srv::SetBool;
  auto charger_fault = node->create_service<Toggle>(
      "simulation/charger_comms_error", [&power](const Toggle::Request::SharedPtr req, Toggle::Response::SharedPtr res) {
        power.set_comms_error(req->data);
        res->success = true;
      });
  auto timer = node->create_wall_timer(std::chrono::milliseconds(20), [&] {
    const auto target = plant.step(0.02, Clock::now());
    io.publish(target, plant.snapshot());
  });
  rclcpp::spin(node);
  // xbot back-end services own process-lifetime worker threads. End the emulator
  // atomically before their objects can be destroyed while a tick is running.
  std::_Exit(0);
}
