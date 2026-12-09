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
#include <array>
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
    double v[6]{s.wheel_vx, 0, 0, 0, 0, s.wheel_wz};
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
    plant_.blade(v);
  }
  void OnStop() override {
    plant_.blade(0.0);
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
    SendMowerMotorCurrent(std::abs(s.rpm) > 10 ? 1. : 0.);
    CommitTransaction();
  }
  Plant& plant_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000, XBOT_FUNCTION_FOR_METHOD(Blade, &Blade::tick, this)};
};
class Power : public PowerServiceBase {
 public:
  explicit Power(Plant& p) : PowerServiceBase(ids::POWER), plant_(p) {
  }
  void set_comms_error(bool failed) { comms_error_.store(failed); }

 private:
  void OnChargingAllowedChanged(const uint8_t& v) override {
    plant_.charging_allowed(v != 0);
  }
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
  explicit Gyro(Plant& p) : ImuServiceBase(ids::IMU), plant_(p) {
  }

 private:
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
  Gps(Plant& p, bool nmea_ancillary)
      : GpsServiceBase(ids::GPS), plant_(p), nmea_ancillary_(nmea_ancillary) {}

 private:
  void tick() {
    const auto s = plant_.snapshot();
    if (!s.live) return;
    if (nmea_ancillary_) {
      // After a GGA, the physical NMEA driver can keep sending that position
      // and its FIX flag from later GSA/GST callbacks, even after fix loss.
      if (s.gps) nmea_position_ = {s.x, s.y, 0.0};
      StartTransaction();
      SendPosition(nmea_position_.data(), nmea_position_.size());
      SendPositionHorizontalAccuracy(0.02);
      SendPositionVerticalAccuracy(0.03);
      SendFixType("FIX", 3);
      CommitTransaction();
      return;
    }
    const std::string_view quality = s.gps ? "FIX" : "FLOAT";
    double xyz[3]{s.x, s.y, 0.};
    const double cos_yaw = std::cos(s.yaw), sin_yaw = std::sin(s.yaw);
    double v[3]{s.motion.forward * cos_yaw - s.motion.lateral * sin_yaw,
                s.motion.forward * sin_yaw + s.motion.lateral * cos_yaw, 0.};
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
  bool nmea_ancillary_;
  std::array<double, 3> nmea_position_{};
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
  Gps gps(plant, node->declare_parameter("emulate_nmea_ancillary", false));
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
