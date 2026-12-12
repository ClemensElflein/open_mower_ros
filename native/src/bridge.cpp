#include "bridge.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <string_view>

#include <xbot-service/Io.hpp>
#include <xbot-service/portable/system.hpp>

#include "DiffDriveServiceBase.hpp"
#include "EmergencyServiceBase.hpp"
#include "GpsServiceBase.hpp"
#include "HighLevelServiceBase.hpp"
#include "ImuServiceBase.hpp"
#include "MetaServiceBase.hpp"
#include "MowerServiceBase.hpp"
#include "PowerServiceBase.hpp"
#include "gps.hpp"
#include "hardware.hpp"
#include "service_ids.h"
#include "V1EscServiceBase.hpp"
#include "v1_esc_service.hpp"

namespace openmower::v1 {
/// Bind the transport to the hardware and its configured client before starting any services.
void configure_peer(Hardware& hardware);
namespace {
using namespace xbot;
using service::ServiceSchedule;
using datatypes::RpcStatus;

/// Check that a sample has been recorded and its age is below the service limit.
bool fresh(Clock::time_point stamp, Clock::duration limit) {
  return stamp != Clock::time_point{} && Clock::now() - stamp < limit;
}

/// Map sample age, faults and duty to the drive or mower service status.
template <class Status>
Status esc_status(const EscSample& sample, Clock::duration timeout) {
  if (!fresh(sample.time, timeout)) return Status::DISCONNECTED;
  if (sample.fault != 0) return Status::ERROR;
  return std::abs(sample.duty) > 0.001 ? Status::RUNNING : Status::OK;
}

class Meta final : public MetaServiceBase {
 public:
  /// Serve bridge identity and the configured robot variant.
  explicit Meta(Hardware& hardware) : MetaServiceBase(service_ids::META), hardware_(hardware) {}

 private:
  /// Complete a metadata RPC with the exact bytes of a string.
  void respond(uint16_t id, std::string_view text) {
    SendRpcResponse(id, RpcStatus::SUCCESS, text.data(), text.size());
  }
  /// Report the bridge version as the firmware identifier.
  void RPCGetFirmwareVersion(uint16_t id, char*, uint16_t*) override { respond(id, "openmower-v1-bridge/1.0.0"); }
  /// Return the V1 protocol major as a binary integer.
  void RPCGetMajorVersion(uint16_t id) override {
    constexpr uint16_t version = 1;
    SendRpcResponse(id, RpcStatus::SUCCESS, &version, sizeof(version));
  }
  /// Report the robot variant selected by the bridge configuration.
  void RPCGetRobotVariant(uint16_t id, char*, uint16_t*) override { respond(id, hardware_.config().robot_variant); }
  Hardware& hardware_;
};

class Emergency final : public EmergencyServiceBase {
 public:
  /// Connect the emergency service to the mainboard and command heartbeat.
  explicit Emergency(Hardware& hw) : EmergencyServiceBase(service_ids::EMERGENCY), hw_(hw) {}

 private:
  /// Discard queued motion when the emergency service stops.
  void OnStop() override { hw_.invalidate(); }
  /// Accept a two-word heartbeat carrying emergency additions and the latch release request.
  void OnHighLevelEmergencyChanged(const uint16_t* data, uint32_t length) override {
    if (length == 2) hw_.heartbeat(data[0], (data[1] & EmergencyReason::LATCH) != 0);
  }
  /// Publish changes to board, heartbeat and high-level emergency reasons.
  void sample() {
    const auto s = hw_.snapshot();
    uint16_t reason = s.emergency_add;
    if (!s.board_ready || !fresh(s.board_time, hw_.config().board_timeout)) {
      reason |= EmergencyReason::SERVICE_NOT_READY;
    } else {
      const auto mask = s.board.emergency_bitmask;
      if (mask & LL_EMERGENCY_BIT_LATCH) reason |= EmergencyReason::LATCH;
      if (hw_.config().cover_ui) {
        if (mask & (LL_EMERGENCY_BIT_CU_STOP1 | LL_EMERGENCY_BIT_CU_STOP2)) reason |= EmergencyReason::STOP;
        if (mask & (LL_EMERGENCY_BIT_CU_LIFT | LL_EMERGENCY_BIT_CU_LIFTX)) reason |= EmergencyReason::LIFT;
        if (mask & (LL_EMERGENCY_BIT_CU_BUMP | LL_EMERGENCY_BIT_CU_RBUMP)) reason |= EmergencyReason::COLLISION;
        if (mask & 0x80) reason |= 0x8000;
      } else {
        if (mask & LL_EMERGENCY_BIT_STOP) reason |= EmergencyReason::STOP;
        if (mask & LL_EMERGENCY_BIT_LIFT) reason |= EmergencyReason::LIFT;
        if (mask & ~(LL_EMERGENCY_BIT_LATCH | LL_EMERGENCY_BIT_STOP | LL_EMERGENCY_BIT_LIFT)) {
          reason |= 0x8000;
        }
      }
    }
    if (!s.heartbeat_fresh) reason |= EmergencyReason::TIMEOUT_HIGH_LEVEL;
    if ((s.board_time != last_ || reason != reason_) && SendEmergencyReason(reason)) {
      last_ = s.board_time;
      reason_ = reason;
    }
  }
  Hardware& hw_;
  Clock::time_point last_{};
  uint16_t reason_{std::numeric_limits<uint16_t>::max()};
  ServiceSchedule schedule_{*this, 20'000, XBOT_FUNCTION_FOR_METHOD(Emergency, &Emergency::sample, this)};
};

class Drive final : public DiffDriveServiceBase {
 public:
  /// Expose the two wheel controllers through the differential drive service.
  explicit Drive(Hardware& hw) : DiffDriveServiceBase(service_ids::DIFF_DRIVE), hw_(hw) {}

 private:
  /// Require the client and bridge to agree on wheel spacing and encoder scale.
  bool OnStart() override {
    const auto& c = hw_.config();
    return std::abs(WheelTicksPerMeter.value - c.wheel_ticks_per_m) < 1e-6 &&
        std::abs(WheelDistance.value - c.wheel_distance_m) < 1e-6;
  }
  /// Invalidate all targets on loss of the drive service.
  void OnStop() override { hw_.invalidate(); }
  /// Extract forward speed and yaw rate from a six-component twist.
  void OnControlTwistChanged(const double* data, uint32_t length) override {
    if (length == 6) hw_.drive(data[0], data[5]);
  }
  /// Publish each wheel independently and pair measured twist with its encoder counts.
  void sample() {
    const auto s = hw_.snapshot();
    const auto timeout = hw_.config().esc_timeout;
    if (s.left.time != left_) {
      left_ = s.left.time;
      StartTransaction();
      SendLeftESCStatus(esc_status<DriveEscStatus>(s.left, timeout));
      SendLeftESCTemperature(s.left.temperature);
      SendLeftESCCurrent(s.left.current);
      CommitTransaction();
    }
    if (s.right.time != right_) {
      right_ = s.right.time;
      StartTransaction();
      SendRightESCStatus(esc_status<DriveEscStatus>(s.right, timeout));
      SendRightESCTemperature(s.right.temperature);
      SendRightESCCurrent(s.right.current);
      CommitTransaction();
    }
    if (s.motion_time != motion_ && fresh(s.motion_time, timeout)) {
      motion_ = s.motion_time;
      StartTransaction();
      SendActualTwist(s.twist.data(), s.twist.size());
      SendWheelTicks(s.ticks.data(), s.ticks.size());
      CommitTransaction();
    }
  }
  Hardware& hw_;
  Clock::time_point left_{}, right_{}, motion_{};
  ServiceSchedule schedule_{*this, 20'000, XBOT_FUNCTION_FOR_METHOD(Drive, &Drive::sample, this)};
};

class EscTelemetry final : public V1EscServiceBase {
 public:
  /// Expose V1 controller measurements outside the shared drive and mower services.
  explicit EscTelemetry(Hardware& hw) : V1EscServiceBase(esc_service_id), hw_(hw) {}

 private:
  /// Send one transaction per fresh controller sample, omitting unavailable measurements.
  void sample() {
    const auto snapshot = hw_.snapshot();
    const std::array controllers{snapshot.left, snapshot.right, snapshot.blade};
    for (uint8_t id = 0; id < controllers.size(); ++id) {
      const auto& esc = controllers[id];
      if (esc.time == last_[id] || !fresh(esc.time, hw_.config().esc_timeout)) continue;
      last_[id] = esc.time;
      StartTransaction();
      SendController(id);
      SendTicks(esc.tacho);
      if (std::isfinite(esc.rpm)) SendRPM(esc.rpm);
      if (std::isfinite(esc.motor_temperature)) SendMotorTemperature(esc.motor_temperature);
      SendFault(esc.fault);
      CommitTransaction();
    }
  }

  Hardware& hw_;
  std::array<Clock::time_point, 3> last_{};
  ServiceSchedule schedule_{*this, 20'000, XBOT_FUNCTION_FOR_METHOD(EscTelemetry, &EscTelemetry::sample, this)};
};

class Mower final : public MowerServiceBase {
 public:
  /// Attach the mower service to the blade controller and rain sensor.
  explicit Mower(Hardware& hw) : MowerServiceBase(service_ids::MOWER), hw_(hw) {}

 private:
  /// Discard drive and blade targets when the mower service stops.
  void OnStop() override { hw_.invalidate(); }
  /// Pass signed blade demand to the hardware readiness checks.
  void OnMowerSpeedChanged(const float& speed) override { hw_.blade(speed); }
  /// Report blade status transitions, measured RPM when available and new rain readings.
  void sample() {
    const auto s = hw_.snapshot();
    const auto status = esc_status<MowerEscStatus>(s.blade, hw_.config().esc_timeout);
    if (s.blade.time != blade_ || status != status_) {
      blade_ = s.blade.time;
      status_ = status;
      StartTransaction();
      SendMowerStatus(status);
      if (status != MowerEscStatus::DISCONNECTED) {
        SendMowerESCTemperature(s.blade.temperature);
        SendMowerMotorTemperature(s.blade.motor_temperature);
        SendMowerMotorCurrent(s.blade.current);
        if (std::isfinite(s.blade.rpm)) {
          SendMowerMotorRPM(s.blade.rpm);
          SendMowerRunning(std::abs(s.blade.rpm) >= 1.0);
        }
      }
      CommitTransaction();
    }
    if (s.board_ready && s.board_time != board_) {
      board_ = s.board_time;
      SendRainDetected((s.board.status_bitmask & LL_STATUS_BIT_RAIN) != 0);
    }
  }
  Hardware& hw_;
  Clock::time_point board_{}, blade_{};
  MowerEscStatus status_{MowerEscStatus::DISCONNECTED};
  ServiceSchedule schedule_{*this, 20'000, XBOT_FUNCTION_FOR_METHOD(Mower, &Mower::sample, this)};
};

class Power final : public PowerServiceBase {
 public:
  /// Expose mainboard battery and charging measurements.
  explicit Power(Hardware& hw) : PowerServiceBase(service_ids::POWER), hw_(hw) {}

 private:
  /// Publish each fresh power sample once, converting valid percentages to fractions.
  void sample() {
    const auto s = hw_.snapshot();
    if (s.board_time == last_ || !s.board_ready || !fresh(s.board_time, hw_.config().board_timeout)) return;
    last_ = s.board_time;
    StartTransaction();
    SendChargeVoltageADC(s.board.v_charge);
    SendBatteryVoltageADC(s.board.v_system);
    SendChargeCurrent(s.board.charging_current);
    SendChargerEnabled((s.board.status_bitmask & LL_STATUS_BIT_CHARGING) != 0);
    if (s.board.batt_percentage <= 100) SendBatteryPercentage(s.board.batt_percentage / 100.F);
    CommitTransaction();
  }
  Hardware& hw_;
  Clock::time_point last_{};
  ServiceSchedule schedule_{*this, 20'000, XBOT_FUNCTION_FOR_METHOD(Power, &Power::sample, this)};
};

class Imu final : public ImuServiceBase {
 public:
  /// Connect the mainboard inertial sensor to the IMU service.
  explicit Imu(Hardware& hw) : ImuServiceBase(service_ids::IMU), hw_(hw) {}

 private:
  /// Publish fresh XYZ triples in acceleration, angular velocity and magnetic field order.
  void sample() {
    const auto s = hw_.snapshot();
    if (s.imu_time == last_ || !fresh(s.imu_time, hw_.config().board_timeout)) return;
    last_ = s.imu_time;
    const auto& p = s.imu;
    const double axes[]{p.acceleration_mss[0], p.acceleration_mss[1], p.acceleration_mss[2],
                        p.gyro_rads[0], p.gyro_rads[1], p.gyro_rads[2], p.mag_uT[0], p.mag_uT[1], p.mag_uT[2]};
    SendAxes(axes, 9);
  }
  Hardware& hw_;
  Clock::time_point last_{};
  ServiceSchedule schedule_{*this, 10'000, XBOT_FUNCTION_FOR_METHOD(Imu, &Imu::sample, this)};
};

class Panel final : public HighLevelServiceBase {
 public:
  /// Connect the board display and button queue to the high-level service.
  explicit Panel(Hardware& hw) : HighLevelServiceBase(service_ids::HIGH_LEVEL), hw_(hw) {}

 private:
  /// Remember the mode for subsequent GPS quality updates and queue a display refresh.
  void OnStateIDChanged(const HighLevelStatus& value) override {
    mode_ = static_cast<uint8_t>(value);
    hw_.panel(mode_, std::nullopt);
  }
  /// Refresh the displayed GPS quality while retaining the current mode.
  void OnGpsQualityChanged(const float& quality) override { hw_.panel(mode_, quality); }
  /// Drain the event queue and translate fresh button gestures into V1 action names.
  void sample() {
    const auto s = hw_.snapshot();
    const auto events = hw_.take_panel_events();
    if (!s.board_ready) return;
    for (const auto& event : events) {
      if (!fresh(event.received, 250ms) || event.wire.press_duration > 2) continue;
      std::string_view command;
      switch (event.wire.button_id) {
        case 2: command = "v1/home"; break;
        case 3: command = "v1/start"; break;
        case 4: command = "v1/s1"; break;
        case 5: command = event.wire.press_duration == 2 ? "v1/delete_maps" : "v1/s2"; break;
        case 6: if (event.wire.press_duration == 2) command = "v1/reset_emergency"; break;
      }
      if (!command.empty()) SendAction(command.data(), command.size());
    }
  }
  Hardware& hw_;
  uint8_t mode_{};
  ServiceSchedule schedule_{*this, 20'000, XBOT_FUNCTION_FOR_METHOD(Panel, &Panel::sample, this)};
};

class Gps final : public GpsServiceBase {
 public:
  /// Configure the optional serial or TCP receiver used by the GPS service.
  explicit Gps(Hardware& hardware)
      : GpsServiceBase(service_ids::GPS), hardware_(hardware),
        receiver_(hardware.config().gps_port, hardware.config().gps_baudrate, true) {}

 private:
  /// Forward a nonempty RTCM chunk within the service's 255-byte limit.
  void OnRTCMChanged(const uint8_t* bytes, uint32_t length) override {
    if (length && length <= 255) receiver_.write({bytes, length});
  }
  /// Maintain the receiver connection, send optional wheel aiding and publish recent fixes.
  void sample() {
    if (!receiver_.connect(Clock::now())) return;
    const auto now = Clock::now();
    if (generation_ != receiver_.generation()) {
      generation_ = receiver_.generation();
      decoder_.reset();
      wheels_at_ = now;
    }
    const auto& config = hardware_.config();
    if (config.gps_wheel_aiding && Protocol.value == ProtocolType::UBX) {
      const auto state = hardware_.snapshot();
      if (state.motion_time > wheels_at_ && now - wheels_at_ >= 90ms && fresh(state.motion_time, config.esc_timeout)) {
        const auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        receiver_.write(ubx_wheel_ticks(static_cast<uint32_t>(timestamp), state.ticks[0] / config.gps_wheel_tick_divisor,
            state.left.reverse != config.left.reverse, state.ticks[1] / config.gps_wheel_tick_divisor,
            state.right.reverse != config.right.reverse));
        wheels_at_ = state.motion_time;
      }
    }
    const auto bytes = receiver_.read();
    if (auto fix = decoder_.consume(bytes, Clock::now()); fix && fresh(fix->captured, 800ms)) {
      // Fixes carry capture time so the client can account for receiver and transport delays.
      // Claims and heartbeats carry the daemon's current time.
      const auto capture_us = std::chrono::duration_cast<std::chrono::microseconds>(fix->captured.time_since_epoch()).count();
      StartTransaction(static_cast<uint64_t>(capture_us));
      SendPosition(fix->position.data(), fix->position.size());
      SendPositionHorizontalAccuracy(fix->horizontal_accuracy);
      SendPositionVerticalAccuracy(fix->vertical_accuracy);
      SendFixType(fix->kind.data(), fix->kind.size());
      if (fix->velocity_valid) {
        SendMotionVectorENU(fix->motion.data(), fix->motion.size());
        SendMotionHeadingAndAccuracy(fix->heading.data(), fix->heading.size());
      }
      CommitTransaction();
    }
  }
  Hardware& hardware_;
  SerialPort receiver_;
  GpsFrames decoder_;
  Clock::time_point wheels_at_{};
  unsigned generation_{};
  ServiceSchedule schedule_{*this, 10'000, XBOT_FUNCTION_FOR_METHOD(Gps, &Gps::sample, this)};
};
}  // namespace

bool start_bridge(Hardware& hw) {
  // An isolated mower namespace may expose only loopback, with no Ethernet MAC.
  std::random_device random;
  service::system::initSystem(1U + random() % UINT16_MAX);
  configure_peer(hw);
  // The runtime has no Stop API. These services live until the process exits.
  return (new Meta(hw))->start() && (new Emergency(hw))->start() && (new Drive(hw))->start() &&
      (new EscTelemetry(hw))->start() && (new Mower(hw))->start() && (new Power(hw))->start() && (new Imu(hw))->start() &&
      (new Panel(hw))->start() && (hw.config().gps_port.empty() || (new Gps(hw))->start()) &&
      service::Io::start(hw.config().bind_ip.c_str());
}
}  // namespace openmower::v1
