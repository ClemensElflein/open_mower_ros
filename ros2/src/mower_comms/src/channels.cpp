#include "channels.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cctype>
#include <ctime>
#include <cstring>
#include <map>
#include <numbers>
#include <optional>
#include <random>
#include <fstream>
#include <iomanip>
#include <ranges>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <GeographicLib/UTMUPS.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <openmower_interfaces/msg/gnss_course.hpp>
#include <openmower_interfaces/msg/gnss_heading.hpp>
#include <openmower_interfaces/msg/localization_status.hpp>
#include <openmower_interfaces/msg/mission_state.hpp>
#include <openmower_interfaces/srv/mission_command.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <xbot-service-interface/HeatshrinkEncode.hpp>
#include <xbot-service-interface/Socket.hpp>
#include <xbot/config.hpp>

#include "BmsServiceInterfaceBase.hpp"
#include "DiffDriveServiceInterfaceBase.hpp"
#include "EmergencyServiceInterfaceBase.hpp"
#include "GpsServiceInterfaceBase.hpp"
#include "HighLevelServiceInterfaceBase.hpp"
#include "ImuServiceInterfaceBase.hpp"
#include "InputServiceInterfaceBase.hpp"
#include "MetaServiceInterfaceBase.hpp"
#include "MowerServiceInterfaceBase.hpp"
#include "PowerServiceInterfaceBase.hpp"
#include "V1EscServiceInterfaceBase.hpp"
#include "service_ids.h"
#include "v1_esc_service.hpp"
#include "panel_actions.hpp"
#include "released_v2.hpp"
#include "v2_firmware.hpp"
#include "wire_peer.hpp"

namespace mower_comms {
namespace {
using namespace xbot;
using serviceif::Context;
using openmower::v1::esc_service_id;
using openmower_interfaces::msg::EscTelemetry;
using MissionState = openmower_interfaces::msg::MissionState;
using MissionCommand = openmower_interfaces::srv::MissionCommand;

/// Start an ESC sample with unavailable floating-point measurements marked as NaN.
EscTelemetry empty_esc() {
  EscTelemetry result;
  result.rpm = result.current = result.temperature_pcb = result.temperature_motor = NAN;
  return result;
}

/// Validate an explicit unicast IPv4 address and return it in host byte order.
uint32_t ip_address(const std::string& value) {
  in_addr ip{};
  if (inet_pton(AF_INET, value.c_str(), &ip) != 1 || ip.s_addr == INADDR_ANY || IN_MULTICAST(ntohl(ip.s_addr))) {
    throw std::invalid_argument("xbot requires explicit unicast IPv4 bind_ip and peer_ip");
  }
  return ntohl(ip.s_addr);
}

/// Subtract the steady-clock sample age from ROS time, clamping at the ROS epoch.
rclcpp::Time sample_stamp(const rclcpp::Node& node, Clock::time_point sample = wire::observation_time) {
  const auto ros_now = node.now();
  const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - sample).count();
  return rclcpp::Time(std::max<int64_t>(0, ros_now.nanoseconds() - age), ros_now.get_clock_type());
}

/// Select the default metadata registration string for the bridge or V2 board.
std::string firmware_default(const std::string& profile) {
  return profile == "v1" ? "openmower-v1-bridge" : "OPEN_MOWER_V2";
}

/// Keep process-wide ROS arguments from renaming or reconfiguring individual channel nodes.
rclcpp::NodeOptions child_options() { return rclcpp::NodeOptions().use_global_arguments(false); }

// Generated interfaces check service type and version. Filter their view of
// discovery before they register an interest in any non-designated endpoint.
class PeerDiscovery final : public serviceif::ServiceDiscovery {
 public:
  /// Observe multicast announcements on the selected interface alongside xbot discovery.
  PeerDiscovery(serviceif::ServiceDiscovery& source, const std::string& bind, uint32_t peer, bool v2)
      : source_(source), peer_(peer), v2_(v2), observer_(config::sd_multicast_address, config::multicast_port) {
    if (!observer_.SetMulticastIfAddress(bind) || !observer_.Start() ||
        !observer_.JoinMulticast(config::sd_multicast_address) || !observer_.SetReceiveTimeoutMicros(100000)) {
      throw std::runtime_error("cannot observe xbot peers on the configured link");
    }
    watch_ = std::jthread([this](std::stop_token stop) { observe(stop); });
  }
  /// Report whether conflicting metadata endpoints are still within the observation window.
  bool ambiguous() const { return Clock::now() < conflict_until_.load(); }
  /// Subscribe a generated interface to the underlying discovery notifications.
  void RegisterCallbacks(serviceif::ServiceDiscoveryCallbacks* callback) override { source_.RegisterCallbacks(callback); }
  /// Detach an interface from the underlying discovery notifications.
  void UnregisterCallbacks(serviceif::ServiceDiscoveryCallbacks* callback) override { source_.UnregisterCallbacks(callback); }
  /// Supply the designated peer's service with a compatible parser version when available.
  std::unique_ptr<serviceif::ServiceInfo> GetServiceInfo(uint16_t id) override {
    auto info = advertised(id);
    if (info) {
      // Pass the compatible parser version to our generated bindings. The
      // underlying xbot discovery and peer gate retain the actual advertisement.
      if (const auto version = parser_version(*info)) info->description.version = version;
    }
    return info;
  }
  /// Return the original advertisement only for the requested ID and configured peer.
  std::unique_ptr<serviceif::ServiceInfo> advertised(uint16_t id) const {
    auto info = source_.GetServiceInfo(id);
    if (!info || info->service_id_ != id || info->ip != peer_ || info->port == 0) return {};
    return info;
  }
  /// Check whether the advertised service requires a released V2 schema adapter.
  bool uses_released_contract(uint16_t id) const {
    const auto info = advertised(id);
    return info && parser_version(*info) != 0;
  }

 private:
  /// Find the compatible generated parser version or zero when no adaptation applies.
  uint32_t parser_version(const serviceif::ServiceInfo& info) const {
    if (!v2_) return 0;
    return released_v2::current_version(info.service_id_, info.description.type, info.description.version);
  }
  /// Watch for competing metadata ports advertised by the same configured address.
  void observe(std::stop_token stop) {
    std::vector<uint8_t> bytes;
    uint16_t last_port{};
    Clock::time_point last_seen{};
    // Claimed services advertise every 10 seconds. Retain both observations long
    // enough to detect conflicting ports across consecutive announcements.
    constexpr auto lifetime = 12s;
    while (!stop.stop_requested()) {
      uint32_t source_ip{};
      uint16_t source_port{};
      if (!observer_.ReceivePacket(source_ip, source_port, bytes) || source_ip != peer_ ||
          bytes.size() < sizeof(datatypes::XbotHeader)) continue;
      datatypes::XbotHeader header;
      std::memcpy(&header, bytes.data(), sizeof(header));
      if (header.protocol_version != 1 || header.message_type != datatypes::MessageType::SERVICE_ADVERTISEMENT ||
          header.service_id != service_ids::META || header.payload_size != bytes.size() - sizeof(header)) continue;
      try {
        const auto info = nlohmann::json::from_cbor(bytes.begin() + sizeof(header), bytes.end()).get<serviceif::ServiceInfo>();
        if (info.service_id_ != service_ids::META || info.ip != peer_ || info.port == 0) continue;
        const auto now = Clock::now();
        if (last_port && info.port != last_port && now - last_seen < lifetime) conflict_until_.store(now + lifetime);
        last_port = info.port;
        last_seen = now;
      } catch (const nlohmann::json::exception&) {
        // Metadata that the pinned discovery cannot decode does not name a peer.
      }
    }
  }

  serviceif::ServiceDiscovery& source_;
  uint32_t peer_;
  bool v2_;
  serviceif::Socket observer_;
  std::atomic<Clock::time_point> conflict_until_{};
  std::jthread watch_;
};

template <class Base>
class Channel : public Base {
 public:
  /// Pair an xbot service interface with its ROS node and shared telemetry store.
  Channel(uint16_t id, const char* name, const std::string& ns, Context context, ChannelState& state)
      : Base(id, context), node(std::make_shared<rclcpp::Node>(std::string("mower_comms_") + name, ns, child_options())),
        state_(state) {}

  rclcpp::Node::SharedPtr node;

 protected:
  /// Record a successful claim in the supervisor's shared state.
  void OnServiceConnected(uint16_t id) override { state_.connected(id, true); }
  /// Notify the generated client and invalidate samples associated with the lost claim.
  void OnServiceDisconnected(uint16_t id) override {
    Base::OnServiceDisconnected(id);
    state_.connected(id, false);
  }
  ChannelState& state_;
};

class Meta final : public Channel<MetaServiceInterfaceBase> {
 public:
  /// Connect metadata requests to the configured robot profile and peer discovery.
  Meta(const std::string& ns, Context ctx, ChannelState& state, const Settings& settings,
       const PeerDiscovery& discovery)
      : Channel(service_ids::META, "meta", ns, ctx, state), config_(settings), discovery_(discovery) {}

  /// Check firmware and robot identity, discarding RPC results if the claim generation changed.
  void poll() {
    const auto old = state_.get();
    if (!old.claimed[service_ids::META]) return;
    uint16_t major = 0;
    char version[50]{}, variant[50]{};
    uint16_t version_len = sizeof(version), variant_len = sizeof(variant);
    const bool released = discovery_.uses_released_contract(service_ids::META);
    const bool version_ok = CallGetMajorVersion(major, 200) && CallGetFirmwareVersion(version, version_len, 200);
    const bool variant_ok = version_ok && !released && CallGetRobotVariant(variant, variant_len, 200);
    const std::string firmware(version, std::min<size_t>(version_len, strnlen(version, sizeof(version))));
    const bool is_bridge = firmware.starts_with("openmower-v1-bridge/");
    const bool known_release = released && v2_firmware::released(firmware);
    const bool robot_configured = released_v2::configured_robot(config_.firmware_variant);
    const bool released_compatible = known_release && (robot_configured || !config_.commissioned);
    const auto selected_variant = variant_ok ? std::string(variant, strnlen(variant, sizeof(variant))) :
        known_release && robot_configured ? config_.firmware_variant : std::string{};
    const std::scoped_lock lock(state_.mutex);
    if (!state_.samples.claimed[service_ids::META] || state_.samples.generation != old.generation) return;
    state_.samples.compatible = version_ok && major == 1 && ((config_.profile == "v1") == is_bridge) &&
        (config_.profile == "v1" || variant_ok || released_compatible);
    state_.samples.firmware = version_ok ? firmware : std::string{};
    state_.samples.robot_variant = selected_variant;
  }

 private:
  /// Register the configured robot variant before the board starts its peripherals.
  bool OnConfigurationRequested(uint16_t) override {
    StartTransaction(true);
    SetRegisterRobotFirmware(config_.firmware_variant.data(), config_.firmware_variant.size());
    return CommitTransaction();
  }
  const Settings& config_;
  const PeerDiscovery& discovery_;
};

class Emergency final : public Channel<EmergencyServiceInterfaceBase> {
 public:
  /// Connect application heartbeats and firmware emergency reports.
  Emergency(const std::string& ns, Context ctx, ChannelState& state)
      : Channel(service_ids::EMERGENCY, "emergency", ns, ctx, state) {}

  /// Send reason masks for the heartbeat, compatibility state and optional latch release.
  void send(bool clear, bool incompatible) {
    const uint16_t add = incompatible ? EmergencyReason::FIRMWARE_INCOMPATIBLE : 0;
    uint16_t remove = EmergencyReason::HIGH_LEVEL;
    if (!incompatible) remove |= EmergencyReason::FIRMWARE_INCOMPATIBLE;
    if (clear) remove |= EmergencyReason::LATCH | EmergencyReason::MOWER_RPM_TIMEOUT;
    const uint16_t data[]{add, remove};
    SendHighLevelEmergency(data, 2);
  }

 private:
  /// Store emergency reasons together with their projected observation time.
  void OnEmergencyReasonChanged(const uint16_t& reason) override {
    const std::scoped_lock lock(state_.mutex);
    state_.samples.emergency = reason;
    state_.samples.emergency_time = wire::observation_time;
  }
};

class Drive final : public Channel<DiffDriveServiceInterfaceBase> {
 public:
  /// Connect wheel calibration and control to stamped ROS twist feedback.
  Drive(const std::string& ns, Context ctx, ChannelState& state, const Settings& settings)
      : Channel(service_ids::DIFF_DRIVE, "drive", ns, ctx, state), config_(settings),
        twist_(node->create_publisher<geometry_msgs::msg::TwistStamped>("hardware/twist", rclcpp::SensorDataQoS())) {}

  /// Scale forward speed and yaw demand to bounded wire commands.
  void send(const Target& target) {
    const double values[]{std::clamp(target.linear / config_.linear_per_duty, -1.0, 1.0), 0, 0, 0, 0,
        std::clamp(target.angular / config_.angular_per_duty, -1.0, 1.0)};
    SendControlTwist(values, 6);
  }

 private:
  /// Send wheel spacing in metres and the encoder counts per metre together.
  bool OnConfigurationRequested(uint16_t) override {
    StartTransaction(true);
    SetRegisterWheelDistance(config_.wheel_distance);
    SetRegisterWheelTicksPerMeter(config_.ticks_per_meter);
    return CommitTransaction();
  }
  /// Publish complete six-axis feedback in the configured base frame.
  void OnActualTwistChanged(const double* value, uint32_t length) override {
    if (length != 6 || !std::all_of(value, value + 5, [](double v) { return std::isfinite(v); })) return;
    if (config_.profile == "v1" && !std::isfinite(value[5])) return;
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = sample_stamp(*node);
    msg.header.frame_id = config_.base_frame;
    msg.twist.linear.x = value[0]; msg.twist.linear.y = value[1]; msg.twist.linear.z = value[2];
    msg.twist.angular.x = value[3]; msg.twist.angular.y = value[4]; msg.twist.angular.z = wheel_yaw_rate(value[5]);
    twist_->publish(msg);
  }
  /// Resolve firmware-specific wheel feedback to radians per second or return NaN if unknown.
  double wheel_yaw_rate(double measured) const {
    if (config_.profile == "v1") return measured;
    if (!std::isfinite(measured)) return NAN;
    const std::scoped_lock lock(state_.mutex);
    const auto& sample = state_.samples;
    if (!sample.compatible || !sample.peers_match || !sample.claimed[service_ids::DIFF_DRIVE]) return NAN;
    switch (v2_firmware::wheel_yaw(sample.firmware, sample.robot_variant)) {
      case v2_firmware::WheelYaw::RadiansPerSecond:
        return measured;
      case v2_firmware::WheelYaw::HalfWheelSpeedDifference:
        // These builds send half the difference in signed wheel speeds in m/s.
        // Divide the full difference by the configured wheel track for ROS yaw.
        if (config_.commissioned || sample.robot_variant == "Simulation") {
          const double yaw = 2 * measured / config_.wheel_distance;
          if (std::isfinite(yaw)) return yaw;
        }
        break;
      case v2_firmware::WheelYaw::Unknown:
        break;
    }
    return NAN;
  }
  /// Start with no wheel status, sensor readings or tick counts carried over.
  void OnTransactionStart(uint64_t) override {
    left_ = empty_esc();
    right_ = empty_esc();
    left_status_seen_ = right_status_seen_ = false;
    ticks_.reset();
  }
  /// Validate the left status byte and mark that wheel present for this transaction.
  void OnLeftESCStatusChanged(const DriveEscStatus& value) override {
    left_status_seen_ = true;
    esc_status(left_, value);
  }
  /// Validate the right status byte and mark that wheel present for this transaction.
  void OnRightESCStatusChanged(const DriveEscStatus& value) override {
    right_status_seen_ = true;
    esc_status(right_, value);
  }
  /// Stage the left controller board temperature in degrees Celsius.
  void OnLeftESCTemperatureChanged(const float& value) override { left_.temperature_pcb = value; }
  /// Stage the right controller board temperature in degrees Celsius.
  void OnRightESCTemperatureChanged(const float& value) override { right_.temperature_pcb = value; }
  /// Stage the left controller current in amperes.
  void OnLeftESCCurrentChanged(const float& value) override { left_.current = value; }
  /// Stage the right controller current in amperes.
  void OnRightESCCurrentChanged(const float& value) override { right_.current = value; }
  /// Retain encoder counts only when the transaction supplies both wheels.
  void OnWheelTicksChanged(const uint32_t* values, uint32_t length) override {
    if (length == 2) ticks_ = {values[0], values[1]};
  }
  /// Commit the wheels with status reports and timestamp any complete tick pair independently.
  void OnTransactionEnd() override {
    const std::scoped_lock lock(state_.mutex);
    auto& sample = state_.samples;
    if (left_status_seen_) {
      sample.left_time = wire::observation_time;
      sample.left_ok = left_.status_valid && healthy(left_);
      sample.esc[0] = left_.status_valid ? left_ : empty_esc();
    }
    if (right_status_seen_) {
      sample.right_time = wire::observation_time;
      sample.right_ok = right_.status_valid && healthy(right_);
      sample.esc[1] = right_.status_valid ? right_ : empty_esc();
    }
    if (ticks_) {
      sample.wheel_ticks = *ticks_;
      sample.wheel_ticks_time = wire::observation_time;
    }
  }
  /// Classify idle and running drive controllers as healthy.
  static bool healthy(const EscTelemetry& observation) {
    return observation.status == static_cast<uint8_t>(DriveEscStatus::OK) ||
        observation.status == static_cast<uint8_t>(DriveEscStatus::RUNNING);
  }
  /// Preserve the wire status and flag bytes outside the recognized ESC states.
  static void esc_status(EscTelemetry& reading, DriveEscStatus value) {
    reading.status = static_cast<uint8_t>(value);
    reading.status_valid = released_v2::valid_esc_state(reading.status);
  }
  const Settings& config_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_;
  EscTelemetry left_, right_;
  bool left_status_seen_{}, right_status_seen_{};
  std::optional<std::array<uint32_t, 2>> ticks_;
};

class Mower final : public Channel<MowerServiceInterfaceBase> {
 public:
  /// Subscribe to blade and rain feedback with access to the board's advertised schema.
  Mower(const std::string& ns, Context ctx, ChannelState& state, const PeerDiscovery& discovery)
      : Channel(service_ids::MOWER, "blade", ns, ctx, state), discovery_(discovery) {}

 private:
  /// Clear the blade sample so missing fields cannot reuse prior observations.
  void OnTransactionStart(uint64_t) override {
    reading_ = empty_esc();
    status_seen_ = false;
  }
  /// Record the reported blade state and whether its wire value is recognized.
  void OnMowerStatusChanged(const MowerEscStatus& value) override {
    status_seen_ = true;
    reading_.status = static_cast<uint8_t>(value);
    reading_.status_valid = released_v2::valid_esc_state(reading_.status);
  }
  /// Stage measured blade RPM for the current status report.
  void OnMowerMotorRPMChanged(const float& value) override { reading_.rpm = value; }
  /// Stage motor temperature in degrees Celsius pending sensor availability checks.
  void OnMowerMotorTemperatureChanged(const float& value) override { reading_.temperature_motor = value; }
  /// Stage the blade controller's PCB temperature in degrees Celsius.
  void OnMowerESCTemperatureChanged(const float& value) override { reading_.temperature_pcb = value; }
  /// Stage blade motor current in amperes.
  void OnMowerMotorCurrentChanged(const float& value) override { reading_.current = value; }
  /// Accept only binary values for the separate blade running indicator.
  void OnMowerRunningChanged(const uint8_t& value) override {
    reading_.running_valid = value <= 1;
    reading_.running = value == 1;
  }
  /// Timestamp valid rain updates independently of blade telemetry.
  void OnRainDetectedChanged(const uint8_t& rain) override {
    if (rain > 1) return;
    const std::scoped_lock lock(state_.mutex);
    state_.samples.rain = rain != 0;
    state_.samples.rain_time = wire::observation_time;
  }
  /// Commit blade health and timestamp only usable RPM and motor temperature measurements.
  void OnTransactionEnd() override {
    if (!status_seen_) return;
    const bool released = discovery_.uses_released_contract(service_ids::MOWER);
    const std::scoped_lock lock(state_.mutex);
    auto& sample = state_.samples;
    if (!reading_.status_valid) reading_ = empty_esc();
    // The YFR4 reports PCB temperature only. A released mower without a
    // configured identity cannot establish which ESC sent the wire value.
    if (released && (sample.robot_variant.empty() || sample.robot_variant == "YardForce-V4")) {
      reading_.temperature_motor = NAN;
    }
    sample.blade_time = wire::observation_time;
    sample.esc[2] = reading_;
    const auto status = static_cast<MowerEscStatus>(reading_.status);
    sample.blade_ok = reading_.status_valid && (status == MowerEscStatus::OK || status == MowerEscStatus::RUNNING);
    sample.blade_rpm = reading_.rpm;
    sample.motor_temperature = reading_.temperature_motor;
    sample.rpm_time = sample.blade_ok && std::isfinite(reading_.rpm) ? wire::observation_time : Clock::time_point{};
    sample.motor_temperature_time = sample.blade_ok && std::isfinite(reading_.temperature_motor)
        ? wire::observation_time : Clock::time_point{};
  }
  const PeerDiscovery& discovery_;
  EscTelemetry reading_;
  bool status_seen_{};
};

class V1Esc final : public Channel<V1EscServiceInterfaceBase> {
 public:
  /// Connect the V1 bridge's optional raw controller telemetry service.
  V1Esc(const std::string& ns, Context ctx, ChannelState& state)
      : Channel(esc_service_id, "v1_esc", ns, ctx, state) {}

 private:
  /// Require a fresh controller selection and clear all supplemental fields.
  void OnTransactionStart(uint64_t) override {
    controller_.reset();
    reading_ = empty_esc();
  }
  /// Accept controller indices for the left wheel, right wheel or blade.
  void OnControllerChanged(const uint8_t& value) override { if (value < 3) controller_ = value; }
  /// Mark the raw tick count present even when it is zero.
  void OnTicksChanged(const uint32_t& value) override {
    reading_.ticks_valid = true;
    reading_.ticks = value;
  }
  /// Retain measured controller RPM for this V1 sample.
  void OnRPMChanged(const double& value) override { reading_.rpm = value; }
  /// Stage the optional motor sensor reading in degrees Celsius.
  void OnMotorTemperatureChanged(const double& value) override { reading_.temperature_motor = value; }
  /// Record the raw controller fault code, distinguishing zero from an absent field.
  void OnFaultChanged(const uint32_t& value) override {
    reading_.fault_valid = true;
    reading_.fault = value;
  }
  /// Commit a controller sample only when its service matches the verified bridge.
  void OnTransactionEnd() override {
    if (!controller_) return;
    const std::scoped_lock lock(state_.mutex);
    if (state_.samples.v1_esc_matches) state_.samples.v1_esc[*controller_] = {wire::observation_time, reading_};
  }
  std::optional<uint8_t> controller_;
  EscTelemetry reading_;
};

class Power final : public Channel<PowerServiceInterfaceBase> {
 public:
  /// Connect power transactions and charge settings to the ROS battery publisher.
  Power(const std::string& ns, Context ctx, ChannelState& state, const Settings& settings)
      : Channel(service_ids::POWER, "power", ns, ctx, state), config_(settings),
        battery_(node->create_publisher<sensor_msgs::msg::BatteryState>("hardware/battery", rclcpp::SensorDataQoS())) {}

 private:
  /// Configure V2 charging limits while leaving V1 charge policy to the bridge.
  bool OnConfigurationRequested(uint16_t) override {
    if (config_.profile == "v2" && !(config_.battery_critical_low > 0 && config_.battery_critical_high > config_.battery_critical_low &&
          config_.battery_empty > 0 && config_.battery_full > config_.battery_empty)) return false;
    StartTransaction(true);
    SetRegisterBatteryEmptyVoltage(config_.battery_empty);
    SetRegisterBatteryFullVoltage(config_.battery_full);
    SetRegisterCriticalBatteryLowVoltage(config_.battery_critical_low);
    SetRegisterCriticalBatteryHighVoltage(config_.battery_critical_high);
    if (config_.charge_voltage > 0.0) SetRegisterChargeVoltage(config_.charge_voltage);
    if (config_.charge_current > 0.0) SetRegisterChargeCurrent(config_.charge_current);
    if (config_.charge_termination_current > 0.0) SetRegisterTerminationCurrent(config_.charge_termination_current);
    if (config_.charge_precharge_current > 0.0) SetRegisterPreChargeCurrent(config_.charge_precharge_current);
    if (config_.profile == "v2") {
      if (config_.system_current > 0.0) SetRegisterSystemCurrent(config_.system_current);
      if (config_.charge_recharge_voltage >= 0)
        SetRegisterReChargeVoltage(static_cast<ReChargeVoltages>(config_.charge_recharge_voltage));
      SetRegisterDangerouslyOverrideHardwareChargeCurrentLimit(0);
      SetRegisterLogDebug(config_.power_log_debug);
    }
    return CommitTransaction();
  }
  /// Clear optional power readings before receiving the next transaction.
  void OnTransactionStart(uint64_t) override { reading_ = {}; }
  /// Drop failed charger data, select a voltage source and publish battery state.
  void OnTransactionEnd() override {
    reading_.time = wire::observation_time;
    if (config_.profile == "v2") discard_failed_charger(reading_);
    PackReading pack;
    {
      const std::scoped_lock lock(state_.mutex);
      state_.samples.power = reading_;
      pack = state_.samples.pack;
    }
    const auto now = Clock::now();
    const auto voltage = battery_voltage(reading_, pack, now, config_.profile == "v1");
    const auto is_charging = charging(reading_, now);
    sensor_msgs::msg::BatteryState msg;
    msg.header.stamp = sample_stamp(*node, valid_voltage(voltage.value) ? voltage.time : reading_.time);
    msg.voltage = voltage.value;
    msg.percentage = reading_.percentage;
    const auto empty = config_.battery_empty > 0 ? config_.battery_empty : config_.battery_low;
    if (valid_voltage(voltage.value) && empty > 0 && config_.battery_full > empty) {
      msg.percentage = std::clamp((voltage.value - empty) / (config_.battery_full - empty), 0.0, 1.0);
    }
    msg.current = is_charging ? reading_.charging_current : NAN;
    msg.temperature = msg.charge = msg.capacity = msg.design_capacity = NAN;
    msg.present = valid_voltage(voltage.value);
    msg.power_supply_status = is_charging ? msg.POWER_SUPPLY_STATUS_CHARGING : msg.POWER_SUPPLY_STATUS_UNKNOWN;
    battery_->publish(msg);
  }
  /// Stage charger-reported battery voltage separately from the board ADC.
  void OnBatteryVoltageChanged(const float& value) override { reading_.battery_charger = value; }
  /// Stage the board ADC's independent battery measurement in volts.
  void OnBatteryVoltageADCChanged(const float& value) override { reading_.battery_adc = value; }
  /// Record dock contact voltage reported by the charger.
  void OnChargeVoltageChanged(const float& value) override { reading_.contact_charger = value; }
  /// Record dock contact voltage measured by the board ADC.
  void OnChargeVoltageADCChanged(const float& value) override { reading_.contact_adc = value; }
  /// Stage charging current in amperes for charge detection.
  void OnChargeCurrentChanged(const float& value) override { reading_.charging_current = value; }
  /// Accept a battery fraction in the closed interval from zero to one.
  void OnBatteryPercentageChanged(const float& value) override { reading_.percentage = value >= 0 && value <= 1 ? value : NAN; }
  /// Distinguish a valid disabled charger from an invalid enable flag.
  void OnChargerEnabledChanged(const uint8_t& value) override {
    reading_.charger_enabled_valid = value <= 1;
    reading_.charger_enabled = value == 1;
  }
  /// Copy the bounded status text used to detect charger communication faults.
  void OnChargingStatusChanged(const char* value, uint32_t length) override {
    reading_.charging_status.assign(value, strnlen(value, std::min<uint32_t>(length, 25)));
  }
  /// Stage the independent DC/DC converter input current in amperes.
  void OnDCDCInputCurrentChanged(const float& value) override { reading_.dcdc_input_current = value; }
  /// Stage the charger's input current in amperes.
  void OnChargerInputCurrentChanged(const float& value) override { reading_.charger_input_current = value; }
  const Settings& config_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_;
  PowerReading reading_;
};

class Imu final : public Channel<ImuServiceInterfaceBase> {
 public:
  /// Connect a nine-axis sensor to ROS IMU and magnetic field publishers.
  Imu(const std::string& ns, Context ctx, ChannelState& state, const Settings& settings)
      : Channel(service_ids::IMU, "imu", ns, ctx, state), config_(settings),
        sensor_(node->create_publisher<sensor_msgs::msg::Imu>("hardware/imu", rclcpp::SensorDataQoS())),
        mag_(node->create_publisher<sensor_msgs::msg::MagneticField>("hardware/magnetic_field", rclcpp::SensorDataQoS())) {}

 private:
  /// Program the signed axis mapping for all three sensor axes.
  bool OnConfigurationRequested(uint16_t) override {
    const int8_t mapping[]{static_cast<int8_t>(config_.axis_remap[0]), static_cast<int8_t>(config_.axis_remap[1]),
        static_cast<int8_t>(config_.axis_remap[2])};
    StartTransaction(true);
    SetRegisterAxisRemap(mapping, 3);
    return CommitTransaction();
  }
  /// Publish finite inertial data and convert valid magnetic measurements from microtesla to tesla.
  void OnAxesChanged(const double* value, uint32_t length) override {
    if (length != 9 || !std::all_of(value, value + 6, [](double v) { return std::isfinite(v); })) return;
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = sample_stamp(*node);
    msg.header.frame_id = config_.imu_frame;
    msg.orientation_covariance[0] = -1;
    msg.linear_acceleration.x = value[0]; msg.linear_acceleration.y = value[1]; msg.linear_acceleration.z = value[2];
    msg.angular_velocity.x = value[3]; msg.angular_velocity.y = value[4]; msg.angular_velocity.z = value[5];
    sensor_->publish(msg);
    if (!std::all_of(value + 6, value + length, [](double v) { return std::isfinite(v); })) return;
    sensor_msgs::msg::MagneticField mag;
    mag.header = msg.header;
    mag.magnetic_field.x = value[6] * 1e-6;
    mag.magnetic_field.y = value[7] * 1e-6;
    mag.magnetic_field.z = value[8] * 1e-6;
    mag_->publish(mag);
  }
  const Settings& config_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr sensor_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_;
};

/// Format decimal degrees, height and fix quality as a checksummed GGA sentence using current UTC.
std::string gga(double lat, double lon, double height, int quality) {
  const auto coordinate = [](double value, int width) {
    const auto degrees = static_cast<int>(std::abs(value));
    const auto minutes = (std::abs(value) - degrees) * 60;
    std::ostringstream result;
    result << std::setfill('0') << std::setw(width) << degrees << std::setw(8) << std::fixed << std::setprecision(5) << minutes;
    return result.str();
  };
  std::time_t now = std::time(nullptr);
  std::tm utc{};
  gmtime_r(&now, &utc);
  std::ostringstream payload;
  payload << "GPGGA," << std::put_time(&utc, "%H%M%S") << ',' << coordinate(lat, 2) << ',' << (lat < 0 ? 'S' : 'N')
          << ',' << coordinate(lon, 3) << ',' << (lon < 0 ? 'W' : 'E') << ',' << quality << ",00,,"
          << std::fixed << std::setprecision(2) << height << ",M,,M,,";
  const auto text = payload.str();
  uint8_t checksum{};
  for (const auto c : text) checksum ^= c;
  std::ostringstream sentence;
  sentence << '$' << text << '*' << std::uppercase << std::hex << std::setw(2) << std::setfill('0') << +checksum;
  return sentence.str();
}

class Gps final : public Channel<GpsServiceInterfaceBase> {
  using Course = openmower_interfaces::msg::GnssCourse;
  using Heading = openmower_interfaces::msg::GnssHeading;

 public:
  /// Configure GPS publishers, correction input and optional map projection for the selected profile.
  Gps(const std::string& ns, Context ctx, ChannelState& state, const Settings& settings)
      : Channel(service_ids::GPS, "gps", ns, ctx, state), config_(settings),
        fix_(node->create_publisher<sensor_msgs::msg::NavSatFix>("hardware/fix", rclcpp::SensorDataQoS())),
        local_(node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("hardware/gnss_local", rclcpp::SensorDataQoS())),
        velocity_(node->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("hardware/gnss_velocity", rclcpp::SensorDataQoS())),
        gga_(node->create_publisher<std_msgs::msg::String>("hardware/gga", 1)),
        rtcm_(node->create_subscription<std_msgs::msg::UInt8MultiArray>("hardware/rtcm", rclcpp::QoS(10),
            [this](const std_msgs::msg::UInt8MultiArray& msg) { inject(msg.data); })) {
    if (config_.gps_datum_set) {
      GeographicLib::UTMUPS::Forward(config_.gps_datum_lat, config_.gps_datum_lon, zone_, north_, east_, northing_);
    }
    if (config_.profile == "v2") {
      heading_ = node->create_publisher<Heading>("hardware/gnss_heading", rclcpp::SensorDataQoS());
    } else {
      course_ = node->create_publisher<Course>("hardware/gnss_course", rclcpp::SensorDataQoS());
    }
  }

 private:
  /// Withdraw the current caster position when the GPS claim ends.
  void OnServiceDisconnected(uint16_t id) override {
    Channel::OnServiceDisconnected(id);
    invalidate_gga();
  }
  /// Publish an empty sentence once to invalidate the previously advertised GGA.
  void invalidate_gga() {
    if (last_gga_ == Clock::time_point{}) return;
    gga_->publish(std_msgs::msg::String{});
    last_gga_ = {};
  }
  /// Publish a valid geographic caster position at most every ten seconds or withdraw it on loss.
  void live_gga(bool position_valid, int quality) {
    if (!position_valid) {
      invalidate_gga();
      return;
    }
    const auto now = Clock::now();
    if (last_gga_ != Clock::time_point{} && now - last_gga_ < 10s) return;
    auto [lat, lon, height] = position_;
    if (!config_.gps_absolute && config_.profile == "v2") {
      if (zone_ < 0) return;
      try {
        GeographicLib::UTMUPS::Reverse(zone_, north_, east_ + position_[0], northing_ + position_[1], lat, lon);
      } catch (const GeographicLib::GeographicErr&) {
        invalidate_gga();
        return;
      }
      height += config_.gps_datum_height;
    }
    if (!std::isfinite(lat) || std::abs(lat) > 90 || !std::isfinite(lon) || std::abs(lon) > 180 ||
        !std::isfinite(height)) {
      invalidate_gga();
      return;
    }
    std_msgs::msg::String sentence;
    sentence.data = gga(lat, lon, height, quality);
    gga_->publish(sentence);
    last_gga_ = now;
  }
  /// Apply grid convergence to vehicle yaw and publish map heading with variance in radians squared.
  void absolute_heading() {
    if (!heading_ || zone_ < 0 || !std::isfinite(yaw_) || !std::isfinite(yaw_accuracy_)) return;
    int zone;
    bool north;
    double x, y, convergence, scale;
    try {
      GeographicLib::UTMUPS::Forward(position_[0], position_[1], zone, north, x, y, convergence, scale, zone_);
    } catch (const GeographicLib::GeographicErr&) {
      return;
    }
    if (north != north_) return;
    Heading message;
    message.header.stamp = stamp_;
    message.header.frame_id = "map";
    message.yaw_rad = std::remainder(yaw_ + convergence * std::numbers::pi / 180.0, 2 * std::numbers::pi);
    message.variance_rad2 = yaw_accuracy_ * yaw_accuracy_;
    heading_->publish(message);
  }
  /// Forward an RTCM frame in chunks of at most 255 bytes and stop at the first send failure.
  void inject(const std::vector<uint8_t>& data) {
    // An RTCM frame has at most 1023 bytes of payload plus header and CRC.
    if (data.empty() || data.size() > 1029) return;
    for (size_t i = 0; i < data.size(); i += 255) {
      if (!SendRTCM(data.data() + i, std::min<size_t>(255, data.size() - i))) break;
    }
  }
  /// Configure the UART, baud rate and receiver protocol as one transaction.
  bool OnConfigurationRequested(uint16_t) override {
    StartTransaction(true);
    SetRegisterBaudrate(config_.gps_baudrate);
    SetRegisterProtocol(config_.gps_nmea ? ProtocolType::NMEA : ProtocolType::UBX);
    SetRegisterUart(config_.gps_uart);
    return CommitTransaction();
  }
  /// Reset all GPS fields and assign a common ROS observation stamp.
  void OnTransactionStart(uint64_t) override {
    position_.fill(NAN);
    velocity_sample_.fill(NAN);
    motion_heading_ = motion_heading_accuracy_ = NAN;
    horizontal_ = vertical_ = yaw_ = yaw_accuracy_ = NAN;
    quality_.clear();
    stamp_ = sample_stamp(*node);
  }
  /// Retain a complete three-component geographic or local position.
  void OnPositionChanged(const double* value, uint32_t length) override {
    if (length == position_.size()) std::copy_n(value, length, position_.begin());
  }
  /// Stage a complete east, north and up velocity vector.
  void OnMotionVectorENUChanged(const double* value, uint32_t length) override {
    if (length == velocity_sample_.size()) std::copy_n(value, length, velocity_sample_.begin());
  }
  /// Record course over ground only with a positive angular uncertainty.
  void OnMotionHeadingAndAccuracyChanged(const double* value, uint32_t length) override {
    if (length == 2 && std::isfinite(value[0]) && std::isfinite(value[1]) && value[1] > 0) {
      motion_heading_ = value[0];
      motion_heading_accuracy_ = value[1];
    }
  }
  /// Record horizontal position uncertainty in metres.
  void OnPositionHorizontalAccuracyChanged(const double& value) override { horizontal_ = value; }
  /// Record vertical position uncertainty in metres.
  void OnPositionVerticalAccuracyChanged(const double& value) override { vertical_ = value; }
  /// Copy the bounded wire fix classification for end-of-transaction validation.
  void OnFixTypeChanged(const char* value, uint32_t length) override {
    quality_.assign(value, strnlen(value, length));
  }
  /// Accept vehicle yaw and positive uncertainty when the optional validity flag permits it.
  void OnVehicleHeadingAndAccuracyChanged(const double* value, uint32_t length) override {
    if ((length == 2 || (length == 3 && value[2] == 1.0)) &&
        std::isfinite(value[0]) && std::isfinite(value[1]) && value[1] > 0) {
      yaw_ = value[0];
      yaw_accuracy_ = value[1];
    }
  }
  /// Publish fix or local pose, motion and caster updates using this transaction's quality evidence.
  void OnTransactionEnd() override {
    const bool finite_position = std::ranges::all_of(position_, [](double v) { return std::isfinite(v); });
    const bool finite_accuracy = std::isfinite(horizontal_) && std::isfinite(vertical_) && horizontal_ > 0 && vertical_ > 0;
    const bool fixed = quality_ == "FIX";
    const bool known_fix = fixed || quality_ == "FLOAT" || quality_ == "SINGLE";
    // The V2 service omits FixType on ordinary standalone positions in both
    // protocols. A current position can bootstrap a caster before RTK exists.
    const bool provisional = config_.profile == "v2" && quality_.empty() && finite_accuracy;
    live_gga(finite_position && (known_fix || provisional), fixed ? 4 : quality_ == "FLOAT" ? 5 : 1);
    if (config_.gps_absolute || config_.profile == "v1") {
      sensor_msgs::msg::NavSatFix msg;
      msg.header.frame_id = config_.gps_frame;
      msg.header.stamp = stamp_;
      msg.latitude = position_[0]; msg.longitude = position_[1]; msg.altitude = position_[2];
      const bool valid = finite_position && std::abs(msg.latitude) <= 90 && std::abs(msg.longitude) <= 180 && known_fix;
      msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
      msg.status.status = !valid ? sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX
          : quality_ == "FIX" ? sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX : sensor_msgs::msg::NavSatStatus::STATUS_FIX;
      if (valid && finite_accuracy) {
        msg.position_covariance[0] = msg.position_covariance[4] = horizontal_ * horizontal_;
        msg.position_covariance[8] = vertical_ * vertical_;
        msg.position_covariance_type = msg.COVARIANCE_TYPE_DIAGONAL_KNOWN;
      }
      fix_->publish(msg);
      if (valid && finite_accuracy && fixed) absolute_heading();
    } else {
      geometry_msgs::msg::PoseWithCovarianceStamped msg;
      msg.header.frame_id = "map";
      msg.header.stamp = stamp_;
      msg.pose.pose.position.x = position_[0]; msg.pose.pose.position.y = position_[1]; msg.pose.pose.position.z = position_[2];
      msg.pose.pose.orientation.w = 1;
      const bool valid = finite_position && finite_accuracy && fixed;
      msg.pose.covariance[0] = msg.pose.covariance[7] = valid ? horizontal_ * horizontal_ : -1;
      msg.pose.covariance[14] = valid ? vertical_ * vertical_ : -1;
      msg.pose.covariance[21] = msg.pose.covariance[28] = msg.pose.covariance[35] = -1;
      if (valid && std::isfinite(yaw_) && std::isfinite(yaw_accuracy_)) {
        msg.pose.pose.orientation.z = std::sin(yaw_ / 2);
        msg.pose.pose.orientation.w = std::cos(yaw_ / 2);
        msg.pose.covariance[35] = yaw_accuracy_ * yaw_accuracy_;
      }
      local_->publish(msg);
    }
    if (known_fix && std::ranges::all_of(velocity_sample_, [](double v) { return std::isfinite(v); })) {
      geometry_msgs::msg::TwistWithCovarianceStamped msg;
      msg.header.stamp = stamp_;
      msg.header.frame_id = "map";
      msg.twist.twist.linear.x = velocity_sample_[0];
      msg.twist.twist.linear.y = velocity_sample_[1];
      msg.twist.twist.linear.z = velocity_sample_[2];
      // Neither pinned firmware schema supplies the velocity covariance.
      msg.twist.covariance[0] = -1;
      velocity_->publish(msg);
      if (course_ && quality_ == "FIX" && finite_position && finite_accuracy &&
          std::isfinite(motion_heading_accuracy_)) {
        Course course;
        course.header.stamp = stamp_;
        course.header.frame_id = config_.gps_frame;
        course.course_rad = motion_heading_;
        course.variance_rad2 = motion_heading_accuracy_ * motion_heading_accuracy_;
        course.speed_mps = std::hypot(velocity_sample_[0], velocity_sample_[1]);
        course_->publish(course);
      }
    }
  }
  const Settings& config_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr local_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_;
  rclcpp::Publisher<Course>::SharedPtr course_;
  rclcpp::Publisher<Heading>::SharedPtr heading_;
  int zone_{-1};
  bool north_{true};
  double east_{}, northing_{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gga_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr rtcm_;
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  Clock::time_point last_gga_{};
  std::array<double, 3> position_{}, velocity_sample_{};
  double horizontal_{NAN}, vertical_{NAN}, yaw_{NAN}, yaw_accuracy_{NAN};
  double motion_heading_{NAN}, motion_heading_accuracy_{NAN};
  std::string quality_;
};

class PanelCommands {
 public:
  /// Create the mission client and a unique request ID prefix for this panel session.
  explicit PanelCommands(const rclcpp::Node::SharedPtr& node) : node_(node),
      client_(node->create_client<MissionCommand>("mission/command")),
      feedback_(node->create_publisher<std_msgs::msg::String>("hardware/panel_result", 10)) {
    std::random_device random;
    token_ = std::to_string(random()) + "-" + std::to_string(random());
  }

  /// Set the mission context used to resolve the next gesture.
  void set_context(std::string_view context) {
    const std::scoped_lock lock(mutex_);
    context_ = context;
  }

  /// Resolve and deduplicate gestures, then submit an asynchronous mission command.
  void send(std::string input) {
    if (input.empty()) return;
    const auto now = Clock::now();
    std::scoped_lock lock(mutex_);
    const std::string name(panel_action(input, context_));
    // Deduplicate raw gestures across state changes and normalized actions
    // arriving through both the input service and the high-level register.
    if ((input == last_input_ || name == last_) && now - last_time_ < 350ms) return;
    last_input_ = input;
    last_ = name;
    last_time_ = now;
    if (name.empty()) { result(input + " rejected: unavailable in current state"); return; }
    if (!client_->service_is_ready()) { result(name + " rejected: mission offline"); return; }
    if (pending_) client_->remove_pending_request(*pending_);
    auto request = std::make_shared<MissionCommand::Request>();
    request->request_id = "panel-" + token_ + '-' + std::to_string(++sequence_);
    request->command = name;
    pending_ = client_->async_send_request(request, [this, name](rclcpp::Client<MissionCommand>::SharedFuture response) {
      const auto reply = response.get();
      result(name + (reply->accepted ? " accepted" : " rejected: " + reply->reason_code));
    }).request_id;
  }

 private:
  /// Publish the panel command outcome or local rejection reason.
  void result(std::string text) {
    std_msgs::msg::String msg;
    msg.data = std::move(text);
    feedback_->publish(msg);
  }
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<MissionCommand>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr feedback_;
  std::mutex mutex_;
  std::optional<int64_t> pending_;
  std::string token_, last_, last_input_, context_;
  Clock::time_point last_time_{};
  uint64_t sequence_{};
};

class Panel final : public Channel<HighLevelServiceInterfaceBase> {
 public:
  /// Mirror mission and localization state to the panel, clearing stale GPS quality.
  Panel(const std::string& ns, Context ctx, ChannelState& state, const Settings& settings)
      : Channel(service_ids::HIGH_LEVEL, "panel", ns, ctx, state), commands_(node),
        max_accuracy_(settings.max_gps_accuracy),
        mission_(node->create_subscription<MissionState>("mission/state", rclcpp::QoS(1).transient_local(),
            [this](const MissionState& msg) { display(msg); })),
        gps_(node->create_subscription<openmower_interfaces::msg::LocalizationStatus>("localization/status", 5,
            [this](const openmower_interfaces::msg::LocalizationStatus& msg) {
              const rclcpp::Time stamp(msg.header.stamp, node->get_clock()->get_clock_type());
              if (stamp > node->now() || (node->now() - stamp).seconds() > 1.0) return;
              last_gps_ = Clock::now();
              const float quality = msg.position_valid && std::isfinite(msg.position_accuracy) &&
                  msg.position_accuracy >= 0 ? std::clamp(1.0 - msg.position_accuracy / max_accuracy_, 0.0, 1.0) : 0.0;
              SendGpsQuality(quality);
            })),
        timeout_(node->create_wall_timer(1s, [this] {
          if (last_gps_ != Clock::time_point{} && Clock::now() - last_gps_ > 1s) {
            SendGpsQuality(0.0F);
            last_gps_ = {};
          }
        })) {}
  /// Share the same command deduplication state with the input service.
  PanelCommands& commands() { return commands_; }

 private:
  /// Dispatch a bounded action string received through the high-level register.
  void OnActionChanged(const char* data, uint32_t count) override { commands_.send(std::string(data, strnlen(data, count))); }
  /// Synchronize gesture context, display mode and path progress with the mission state.
  void display(const MissionState& msg) {
    const auto context = panel_context(msg.state);
    commands_.set_context(context);
    const auto mode = context == "area_recording" ? HighLevelStatus::RECORDING :
        context == "mowing" || context == "paused" || context == "docking" || context == "undocking" ?
        HighLevelStatus::AUTONOMOUS : context == "idle" ? HighLevelStatus::IDLE : HighLevelStatus::UNKNOWN;
    const auto substate = context == "paused" ? HighLevelStatus::SUBSTATE_2 : HighLevelStatus::SUBSTATE_1;
    StartTransaction();
    SendStateID(static_cast<HighLevelStatus>(static_cast<uint8_t>(mode) |
        (static_cast<uint8_t>(substate) << static_cast<uint8_t>(HighLevelStatus::SUBSTATE_SHIFT))));
    SendStateName(msg.state.data(), std::min<size_t>(msg.state.size(), 100));
    SendSubStateName(msg.substate.data(), std::min<size_t>(msg.substate.size(), 100));
    SendCurrentArea(msg.current_area);
    SendCurrentPath(static_cast<int16_t>(std::min<uint32_t>(msg.segment_index, INT16_MAX)));
    SendCurrentPathIndex(static_cast<int16_t>(std::min<uint32_t>(msg.confirmed_index, INT16_MAX)));
    CommitTransaction();
  }
  PanelCommands commands_;
  double max_accuracy_;
  rclcpp::Subscription<MissionState>::SharedPtr mission_;
  rclcpp::Subscription<openmower_interfaces::msg::LocalizationStatus>::SharedPtr gps_;
  rclcpp::TimerBase::SharedPtr timeout_;
  Clock::time_point last_gps_{};
};

class Input final : public Channel<InputServiceInterfaceBase> {
 public:
  /// Validate ordered input definitions and compress the device settings while retaining host actions.
  Input(const std::string& ns, Context ctx, ChannelState& state, const Settings& settings, PanelCommands& commands)
      : Channel(service_ids::INPUT, "input", ns, ctx, state), commands_(commands),
        mission_(node->create_subscription<MissionState>("mission/state", rclcpp::QoS(1).transient_local(),
          [this](const MissionState& msg) {
            const std::scoped_lock lock(mutex_);
            current_ = panel_context(msg.state);
          })) {
    using Json = nlohmann::ordered_json;
    Json config = Json::object();
    if (!settings.input_config_file.empty()) {
      std::ifstream file(settings.input_config_file);
      if (!file) throw std::invalid_argument("cannot open input_config_file");
      file >> config;
    } else if (settings.commissioned) {
      throw std::invalid_argument("commissioned V2 needs input_config_file");
    }
    if (!config.is_object()) throw std::invalid_argument("invalid input_config_file");
    for (auto& driver : config.items()) {
      if (!driver.value().is_array()) throw std::invalid_argument("input config driver must contain an array");
      for (auto& input : driver.value()) {
        if (!input.is_object() || actions_.size() == 64) throw std::invalid_argument("invalid input definition or too many inputs");
        actions_.push_back(input.value("actions", Json::object()).get<std::map<std::string, std::string>>());
        input.erase("name");
        input.erase("actions");
      }
    }
    auto payload = config.dump();
    wire_ = HeatshrinkEncode(reinterpret_cast<uint8_t*>(payload.data()), payload.size());
    if (wire_.size() > 1400) throw std::invalid_argument("input configuration exceeds xbot packet capacity");
  }

 private:
  /// Transfer the compressed input configuration in one transaction.
  bool OnConfigurationRequested(uint16_t) override {
    StartTransaction(true);
    SetRegisterInputConfigs(wire_.data(), wire_.size());
    return CommitTransaction();
  }
  /// Resolve a short or long press against the current context, including emergency acknowledgement.
  void OnInputEventChanged(const uint8_t* data, uint32_t length) override {
    if (length != 2 || data[0] >= actions_.size()) return;
    const auto type = static_cast<InputEventType>(data[1]);
    if (type != InputEventType::SHORT && type != InputEventType::LONG) return;
    const auto& actions = actions_[data[0]];
    const std::scoped_lock lock(mutex_);
    if (current_ == "emergency" && type == InputEventType::LONG &&
        std::ranges::any_of(actions, [](const auto& entry) {
          return entry.first.ends_with("/long") && panel_action(entry.second, {}) == "AcknowledgeEmergency";
        })) {
      commands_.send("AcknowledgeEmergency");
      return;
    }
    auto match = actions.find(current_ + (type == InputEventType::LONG ? "/long" : "/short"));
    if (match == actions.end()) match = actions.find(current_);
    if (match != actions.end()) commands_.send(match->second);
  }
  PanelCommands& commands_;
  std::mutex mutex_;
  std::string current_;
  std::vector<std::map<std::string, std::string>> actions_;
  std::vector<uint8_t> wire_;
  rclcpp::Subscription<MissionState>::SharedPtr mission_;
};

class Bms final : public Channel<BmsServiceInterfaceBase> {
 public:
  /// Connect smart pack telemetry, device identity and diagnostic publishers.
  Bms(const std::string& ns, Context ctx, ChannelState& state, const PeerDiscovery& discovery)
      : Channel(service_ids::BMS, "bms", ns, ctx, state), discovery_(discovery),
        identity_(node->create_publisher<std_msgs::msg::String>("hardware/bms_identity", rclcpp::QoS(1).transient_local())),
        battery_(node->create_publisher<sensor_msgs::msg::BatteryState>("hardware/bms", rclcpp::SensorDataQoS())),
        diagnostics_(node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10)),
        expiry_(node->create_wall_timer(250ms, [this] {
          const std::scoped_lock lock(mutex_);
          expire(Clock::now());
        })) {
    publish_identity();
  }

  /// Refresh identity by RPC only for a live pack and discard replies after a generation change.
  void poll() {
    if (discovery_.uses_released_contract(service_ids::BMS)) return;
    std::optional<uint64_t> request;
    {
      const std::scoped_lock lock(mutex_);
      const auto now = Clock::now();
      expire(now);
      request = pack_.request(now);
    }
    if (!request) return;
    std::string response;
    if (!CallGetDeviceInfo(response, 200)) return;
    if (!response.empty()) {
      const auto identity = nlohmann::json::parse(response, nullptr, false);
      if (!identity.is_object() || identity.empty()) return;
      response = identity.dump();
    }
    const std::scoped_lock lock(mutex_);
    const auto now = Clock::now();
    expire(now);
    if (!pack_.accepts(*request, now)) return;
    switch (pack_identity_.confirm(std::move(response), now)) {
      case PackIdentity::Result::Unchanged: break;
      case PackIdentity::Result::Publish: publish_identity(); break;
      case PackIdentity::Result::RequireSample:
        pack_.replacement(now);
        invalidate_pack(true);
        break;
      case PackIdentity::Result::Absent:
        pack_.replacement(now);
        invalidate_pack();
        break;
    }
  }

 private:
  /// Mirror the confirmed identity or its withdrawal into telemetry and the ROS topic.
  void publish_identity() {
    std_msgs::msg::String msg;
    msg.data = pack_identity_.value();
    {
      const std::scoped_lock lock(state_.mutex);
      state_.samples.bms.identity_json = msg.data;
    }
    identity_->publish(msg);
  }
  /// Withdraw stale pack data and expire identity on its own refresh deadline.
  void expire(Clock::time_point now) {
    if (pack_.expire(now)) invalidate_pack();
    else if (pack_identity_.expire(now)) publish_identity();
  }
  /// Clear shared pack readings and publish unavailability, optionally retaining an identity candidate.
  void invalidate_pack(bool require_confirmation = false) {
    {
      const std::scoped_lock lock(state_.mutex);
      state_.samples.pack = {};
      state_.samples.bms = openmower_interfaces::msg::BmsTelemetry();
      ++state_.samples.pack_generation;
    }
    if (!require_confirmation) pack_identity_.clear();
    publish_identity();
    auto unavailable = empty_battery();
    unavailable.header.stamp = node->now();
    battery_->publish(unavailable);
    publish_diagnostics(unavailable, {}, {}, {});
  }
  /// Begin a new pack generation with no readings on BMS claim.
  void OnServiceConnected(uint16_t id) override {
    Channel::OnServiceConnected(id);
    const std::scoped_lock lock(mutex_);
    pack_.claim(true);
    invalidate_pack();
  }
  /// Withdraw pack readings and invalidate outstanding RPCs on loss of the BMS.
  void OnServiceDisconnected(uint16_t id) override {
    Channel::OnServiceDisconnected(id);
    const std::scoped_lock lock(mutex_);
    pack_.claim(false);
    invalidate_pack();
  }
  /// Initialize absent pack measurements to NaN.
  static sensor_msgs::msg::BatteryState empty_battery() {
    sensor_msgs::msg::BatteryState sample;
    sample.voltage = sample.current = sample.percentage = sample.temperature = NAN;
    sample.capacity = sample.charge = sample.design_capacity = NAN;
    return sample;
  }
  /// Start a stamped, empty pack sample and identify its wire schema.
  void OnTransactionStart(uint64_t) override {
    sample_ = empty_battery();
    released_ = discovery_.uses_released_contract(service_ids::BMS);
    sample_.header.stamp = sample_stamp(*node);
    cycle_count_.reset();
    status_bits_.reset();
    raw_status_.reset();
  }
  /// Validate pack presence and publish only measurements with usable acquisition semantics.
  void OnTransactionEnd() override {
    // BMS v1 sends retained values after failed reads with no acquisition time.
    // A fresh xbot transaction cannot promote those values to live pack data.
    if (released_) return;
    const std::scoped_lock lock(mutex_);
    sample_.present = valid_voltage(sample_.voltage);
    if (pack_.observe(sample_.voltage, wire::observation_time)) invalidate_pack();
    else if (pack_identity_.expire(Clock::now())) publish_identity();
    {
      const std::scoped_lock state_lock(state_.mutex);
      if (sample_.present && !pack_.request(wire::observation_time)) return;
      if (state_.samples.claimed[service_ids::BMS] && wire::observation_time >= state_.samples.pack.time) {
        state_.samples.pack = sample_.present ? PackReading{wire::observation_time, sample_.voltage} : PackReading{};
        auto& bms = state_.samples.bms;
        bms.available = sample_.present;
        bms.voltage = sample_.voltage;
        bms.current = sample_.current;
        bms.relative_state_of_charge = sample_.percentage;
        bms.remaining_capacity = sample_.charge;
        bms.full_charge_capacity = sample_.capacity;
        bms.temperature = sample_.temperature;
        bms.cycle_count_valid = cycle_count_.has_value();
        bms.cycle_count = cycle_count_.value_or(0);
        bms.status_valid = status_bits_.has_value();
        bms.status = status_bits_.value_or(0);
        bms.raw_status_valid = raw_status_.has_value();
        bms.raw_status = raw_status_.value_or(0);
        bms.cell_voltages = sample_.cell_voltage;
      }
    }
    if (status_bits_) {
      using Battery = sensor_msgs::msg::BatteryState;
      if (*status_bits_ & BatteryStatusBit::STATUS_FULLY_CHARGED) sample_.power_supply_status = Battery::POWER_SUPPLY_STATUS_FULL;
      else if (*status_bits_ & BatteryStatusBit::STATUS_DISCHARGING) sample_.power_supply_status = Battery::POWER_SUPPLY_STATUS_DISCHARGING;
      else if (std::isfinite(sample_.current) && sample_.current > 0) sample_.power_supply_status = Battery::POWER_SUPPLY_STATUS_CHARGING;
      if (*status_bits_ & BatteryStatusBit::ALARM_OVER_TEMPERATURE) sample_.power_supply_health = Battery::POWER_SUPPLY_HEALTH_OVERHEAT;
    }
    battery_->publish(sample_);
    publish_diagnostics(sample_, cycle_count_, status_bits_, raw_status_);
  }
  /// Publish pack health, cycle count and interpreted alarm flags as ROS diagnostics.
  void publish_diagnostics(const sensor_msgs::msg::BatteryState& sample, std::optional<uint16_t> cycles,
                           std::optional<uint16_t> status, std::optional<uint16_t> raw) const {
    using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header = sample.header;
    Diagnostic msg;
    msg.name = "OpenMower BMS";
    msg.hardware_id = "smart pack";
    msg.level = sample.present ? Diagnostic::OK : Diagnostic::STALE;
    msg.message = sample.present ? "Smart pack telemetry available" : "Smart pack telemetry unavailable";
    const auto value = [&msg](std::string key, std::string text) {
      diagnostic_msgs::msg::KeyValue entry;
      entry.key = std::move(key);
      entry.value = std::move(text);
      msg.values.push_back(std::move(entry));
    };
    const auto number = [](std::optional<uint16_t> item) { return item ? std::to_string(*item) : "unknown"; };
    value("cycle_count", number(cycles));
    value("battery_status", number(status));
    value("battery_status_raw", number(raw));
    if (status) {
      constexpr std::array words{
        std::pair{BatteryStatusBit::STATUS_FULLY_DISCHARGED, "Fully discharged"},
        std::pair{BatteryStatusBit::STATUS_FULLY_CHARGED, "Fully charged"},
        std::pair{BatteryStatusBit::STATUS_DISCHARGING, "Discharging"},
        std::pair{BatteryStatusBit::STATUS_INITIALIZED, "Initialized"},
        std::pair{BatteryStatusBit::ALARM_REMAINING_TIME, "Remaining-time alarm"},
        std::pair{BatteryStatusBit::ALARM_REMAINING_CAPACITY, "Remaining-capacity alarm"},
        std::pair{BatteryStatusBit::ALARM_TERMINATE_DISCHARGE, "Terminate-discharge alarm"},
        std::pair{BatteryStatusBit::ALARM_OVER_TEMPERATURE, "Overtemperature alarm"},
        std::pair{BatteryStatusBit::ALARM_TERMINATE_CHARGE, "Terminate-charge alarm"},
        std::pair{BatteryStatusBit::ALARM_OVER_CHARGED, "Overcharge alarm"},
      };
      std::string description;
      for (const auto& [bit, label] : words) {
        if ((*status & bit) == 0) continue;
        if (!description.empty()) description += ", ";
        description += label;
      }
      value("battery_status_description", description.empty() ? "No known status bits set" : std::move(description));
    }
    array.status.push_back(std::move(msg));
    diagnostics_->publish(array);
  }
  /// Record pack voltage in volts for presence and freshness checks.
  void OnVoltageChanged(const float& value) override { sample_.voltage = value; }
  /// Stage signed battery current in amperes.
  void OnCurrentChanged(const float& value) override { sample_.current = value; }
  /// Convert out-of-range charge fractions to an unavailable reading.
  void OnRelativeStateOfChargeChanged(const float& value) override { sample_.percentage = value >= 0 && value <= 1 ? value : NAN; }
  /// Stage remaining battery charge in ampere-hours.
  void OnRemainingCapacityChanged(const float& value) override { sample_.charge = value; }
  /// Stage the pack's full-charge capacity in ampere-hours.
  void OnFullChargeCapacityChanged(const float& value) override { sample_.capacity = value; }
  /// Preserve the optional cycle counter, including a reported zero.
  void OnCycleCountChanged(const uint16_t& value) override { cycle_count_ = value; }
  /// Retain interpreted pack alarm and operating-state bits.
  void OnBatteryStatusChanged(const uint16_t& value) override { status_bits_ = value; }
  /// Accept raw status only on schemas that define the field.
  void OnBatteryStatusRawChanged(const uint16_t& value) override {
    if (!released_) raw_status_ = value;
  }
  /// Stage pack temperature in degrees Celsius.
  void OnTemperatureChanged(const float& value) override { sample_.temperature = value; }
  /// Decode up to eight cell readings, retaining missing voltages as NaN.
  void OnCellVoltagesChanged(const float* value, uint32_t length) override {
    sample_.cell_voltage.clear();
    // Field 8 is opaque Extra Data in v1. It can have a length matching
    // float[8], but carries no defined cell voltage observations.
    if (released_ || length > 8) return;
    sample_.cell_voltage.reserve(length);
    for (uint32_t i = 0; i < length; ++i) sample_.cell_voltage.push_back(valid_voltage(value[i]) ? value[i] : NAN);
  }
  const PeerDiscovery& discovery_;
  bool released_{};
  std::mutex mutex_;
  PackEpoch pack_;
  PackIdentity pack_identity_;
  std::optional<uint16_t> cycle_count_, status_bits_, raw_status_;
  sensor_msgs::msg::BatteryState sample_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr identity_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr expiry_;
};
}  // namespace

Settings::Settings(rclcpp::Node& node) {
  profile = node.declare_parameter("profile", std::string("v2"));
  if (profile != "v1" && profile != "v2") throw std::invalid_argument("profile must be v1 or v2");
  bind_ip = node.declare_parameter("bind_ip", std::string("127.0.0.1"));
  peer_ip = node.declare_parameter("peer_ip", std::string("127.0.0.1"));
  ip_address(bind_ip);
  ip_address(peer_ip);
  commissioned = node.declare_parameter("commissioned", false);
  enable_blade = node.declare_parameter("enable_blade", false);
  blade_reversible = node.declare_parameter("blade_reversible", false);
  firmware_variant = node.declare_parameter("firmware_variant", firmware_default(profile));
  if (firmware_variant.empty() || firmware_variant.size() > 49) throw std::invalid_argument("invalid firmware_variant");
  input_config_file = node.declare_parameter("input_config_file", std::string{});
  emergency_latch_file = node.declare_parameter("emergency_latch_file", std::string("/var/lib/openmower/hardware-emergency"));
  base_frame = node.declare_parameter("base_frame", std::string("base_link"));
  imu_frame = node.declare_parameter("imu_frame", base_frame);
  gps_frame = node.declare_parameter("gps_frame", std::string("gps"));
  enable_gps = node.declare_parameter("enable_gps", profile == "v2");
  enable_bms = node.declare_parameter("enable_bms", profile == "v2");
  enable_input = node.declare_parameter("enable_input", profile == "v2");
  gps_absolute = node.declare_parameter("gps_absolute", true);
  gps_datum_set = node.declare_parameter("gps_datum_set", false);
  gps_nmea = node.declare_parameter("gps_nmea", false);
  gps_baudrate = node.declare_parameter("gps_baudrate", 921600);
  gps_uart = node.declare_parameter("gps_uart", 0);
  if (gps_baudrate <= 0 || gps_uart < 0 || gps_uart > 255) throw std::invalid_argument("invalid GPS UART configuration");
  axis_remap = node.declare_parameter("imu_axis_remap", std::vector<int64_t>{1, 2, 3});
  if (axis_remap.size() != 3 || !std::ranges::all_of(axis_remap, [](auto n) { return n != 0 && n >= -3 && n <= 3; })) {
    throw std::invalid_argument("imu_axis_remap must contain three signed, one-based axes");
  }
  const auto measure = [&node](const char* name, double fallback, double min, double max) {
    const auto value = node.declare_parameter(name, fallback);
    if (!std::isfinite(value) || value < min || value > max) throw std::invalid_argument(std::string("invalid ") + name);
    return value;
  };
  gps_datum_lat = measure("gps_datum_lat", 0.0, -90.0, 90.0);
  gps_datum_lon = measure("gps_datum_lon", 0.0, -180.0, 180.0);
  gps_datum_height = measure("gps_datum_height", 0.0, -1500.0, 15000.0);
  max_gps_accuracy = measure("max_gps_accuracy", 0.2, 0.001, 100.0);
  wheel_distance = measure("wheel_distance_m", 0.35, 0.01, 2);
  ticks_per_meter = measure("wheel_ticks_per_m", 1000.0, 1, 10000000);
  linear_per_duty = measure("linear_mps_per_duty", 1.0, 0.001, 10.0);
  angular_per_duty = measure("angular_rps_per_duty", 1.0, 0.001, 100.0);
  blade_target = measure("blade_target", 0.4, -1.0, 1.0);
  battery_low = measure("battery_low_voltage", 0.0, 0.0, 80.0);
  battery_empty = measure("battery_empty_voltage", 0.0, 0.0, 80.0);
  battery_full = measure("battery_full_voltage", 0.0, 0.0, 80.0);
  battery_critical_low = measure("battery_critical_low_voltage", 0.0, 0.0, 80.0);
  battery_critical_high = measure("battery_critical_high_voltage", 0.0, 0.0, 80.0);
  dock_voltage = measure("dock_contact_voltage", 0.0, 0.0, 80.0);
  motor_hot = measure("motor_hot_temperature", 70.0, 0.0, 150.0);
  motor_cold = measure("motor_cold_temperature", 40.0, 0.0, 150.0);
  motor_temperature_required = node.declare_parameter("motor_temperature_required", false);
  motor_temperature_available = node.declare_parameter("motor_temperature_available", true);
  motor_temperature_timeout_ms = node.declare_parameter("motor_temperature_timeout_ms", 1500);
  if (motor_hot <= motor_cold || motor_temperature_timeout_ms <= 0 || motor_temperature_timeout_ms > 3000) {
    throw std::invalid_argument("motor temperature requires hot > cold and a freshness bound up to 3000 ms");
  }
  charge_voltage = measure("charge_voltage", 0.0, 0.0, 80.0);
  charge_current = measure("charge_current", 0.0, 0.0, 50.0);
  charge_termination_current = measure("charge_termination_current", 0.0, 0.0, 50.0);
  charge_precharge_current = measure("charge_precharge_current", 0.0, 0.0, 50.0);
  system_current = measure("system_current", 0.0, 0.0, 50.0);
  charge_recharge_voltage = node.declare_parameter("charge_re_charge_voltage", -1);
  if (charge_recharge_voltage < -1 || charge_recharge_voltage > 3)
    throw std::invalid_argument("charge_re_charge_voltage must be -1 (firmware default) or a register value from 0 to 3");
  power_log_debug = node.declare_parameter("power_log_debug", false);
}

void ChannelState::connected(uint16_t id, bool connected) {
  const std::scoped_lock lock(mutex);
  if (id >= samples.claimed.size()) return;
  const bool was_claimed = samples.claimed[id];
  samples.claimed[id] = connected;
  if (!connected || was_claimed) {
    switch (id) {
      case service_ids::META: samples.compatible = false; samples.firmware.clear(); samples.robot_variant.clear(); break;
      case service_ids::EMERGENCY: samples.emergency_time = {}; break;
      case service_ids::DIFF_DRIVE: samples.left_time = samples.right_time = samples.wheel_ticks_time = {}; break;
      case esc_service_id: samples.v1_esc = {}; break;
      case service_ids::MOWER: samples.blade_time = samples.rpm_time = samples.rain_time = samples.motor_temperature_time = {}; break;
      case service_ids::POWER: samples.power = {}; ++samples.power_generation; break;
      default: break;
    }
  }
  if (id == service_ids::META || id == service_ids::EMERGENCY || id == service_ids::DIFF_DRIVE ||
      id == service_ids::MOWER || id == service_ids::POWER || id == service_ids::IMU || id == service_ids::HIGH_LEVEL) {
    ++samples.generation;
  }
}

Samples ChannelState::get() {
  const std::scoped_lock lock(mutex);
  return samples;
}

struct Channels::Impl {
  /// Start the required and enabled optional clients with the supervisor's namespace and clock mode.
  Impl(rclcpp::Node& supervisor, const Settings& settings, ChannelState& state, Context context)
      : config(settings), shared(state), discovery(*context.serviceDiscovery, config.bind_ip, ip_address(config.peer_ip), config.profile == "v2"),
        ctx{.io = context.io, .serviceDiscovery = &discovery, .ctx = context.ctx},
        ns(supervisor.get_namespace()), meta(ns, ctx, state, config, discovery), emergency(ns, ctx, state),
        drive(ns, ctx, state, config), mower(ns, ctx, state, discovery), power(ns, ctx, state, config),
        imu(ns, ctx, state, config), panel(ns, ctx, state, config) {
    if (config.profile == "v1") v1_esc = std::make_unique<V1Esc>(ns, ctx, state);
    if (config.enable_gps) gps = std::make_unique<Gps>(ns, ctx, state, config);
    if (config.enable_bms) bms = std::make_unique<Bms>(ns, ctx, state, discovery);
    if (config.enable_input) input = std::make_unique<Input>(ns, ctx, state, config, panel.commands());
    const auto sim_time = supervisor.get_parameter("use_sim_time").as_bool();
    for (auto& node : nodes()) node->set_parameter(rclcpp::Parameter("use_sim_time", sim_time));
    meta.Start(); emergency.Start(); drive.Start(); mower.Start(); power.Start(); imu.Start(); panel.Start();
    if (v1_esc) v1_esc->Start();
    if (gps) gps->Start();
    if (bms) bms->Start();
    if (input) input->Start();
  }

  /// Collect ROS nodes for all instantiated channel clients.
  std::vector<rclcpp::Node::SharedPtr> nodes() const {
    std::vector<rclcpp::Node::SharedPtr> result{meta.node, emergency.node, drive.node, mower.node, power.node, imu.node, panel.node};
    if (v1_esc) result.push_back(v1_esc->node);
    if (gps) result.push_back(gps->node);
    if (bms) result.push_back(bms->node);
    if (input) result.push_back(input->node);
    return result;
  }

  /// Verify a single compatible service endpoint and invalidate samples when its port changes.
  bool verify_endpoints() {
    const auto anchor = discovery.advertised(service_ids::META);
    const bool released = discovery.uses_released_contract(service_ids::META);
    bool matches = anchor != nullptr && !discovery.ambiguous();
    if (matches) {
      for (const auto id : {service_ids::EMERGENCY, service_ids::DIFF_DRIVE, service_ids::MOWER,
                            service_ids::POWER, service_ids::IMU, service_ids::HIGH_LEVEL}) {
        const auto service = discovery.advertised(id);
        if (!service || service->port != anchor->port ||
            ((id == service_ids::DIFF_DRIVE || id == service_ids::MOWER) &&
             discovery.uses_released_contract(id) != released)) {
          matches = false;
          break;
        }
      }
      for (const auto id : {service_ids::GPS, service_ids::BMS, service_ids::INPUT}) {
        const auto service = discovery.advertised(id);
        if (service && service->port != anchor->port) { matches = false; break; }
      }
    }
    const auto extension = v1_esc ? discovery.advertised(esc_service_id) : nullptr;
    const std::scoped_lock lock(shared.mutex);
    shared.samples.v1_esc_matches = matches && extension && extension->port == anchor->port;
    if (!shared.samples.v1_esc_matches) shared.samples.v1_esc = {};
    const auto port = matches ? anchor->port : 0;
    if (port != verified_port) {
      if (verified_port != 0) {
        shared.samples.compatible = false;
        shared.samples.emergency_time = shared.samples.left_time = shared.samples.right_time = {};
        shared.samples.power = {};
        shared.samples.pack = {};
        shared.samples.bms = openmower_interfaces::msg::BmsTelemetry();
        shared.samples.v1_esc = {};
        shared.samples.wheel_ticks_time = {};
        ++shared.samples.power_generation;
        ++shared.samples.pack_generation;
        shared.samples.blade_time = shared.samples.rpm_time = shared.samples.rain_time = shared.samples.motor_temperature_time = {};
        ++shared.samples.generation;
      }
      verified_port = port;
    }
    shared.samples.peers_match = matches;
    return matches;
  }

  const Settings& config;
  ChannelState& shared;
  PeerDiscovery discovery;
  Context ctx;
  std::string ns;
  Meta meta;
  Emergency emergency;
  Drive drive;
  Mower mower;
  Power power;
  Imu imu;
  Panel panel;
  std::unique_ptr<V1Esc> v1_esc;
  std::unique_ptr<Gps> gps;
  std::unique_ptr<Bms> bms;
  std::unique_ptr<Input> input;
  uint16_t verified_port{};
};

Channels::Channels(rclcpp::Node& node, const Settings& settings, ChannelState& state, Context context)
    : impl_(std::make_unique<Impl>(node, settings, state, context)) {}
Channels::~Channels() = default;
std::vector<rclcpp::Node::SharedPtr> Channels::nodes() const { return impl_->nodes(); }
void Channels::refresh_metadata() {
  impl_->meta.poll();
  if (impl_->bms) impl_->bms->poll();
}
void Channels::heartbeat(bool clear, bool incompatible) {
  if (impl_->verify_endpoints()) impl_->emergency.send(clear, incompatible);
}
bool Channels::send_target(Target target) {
  const bool linked = impl_->verify_endpoints();
  if (!linked) target = {};
  impl_->drive.send(target);
  const auto duty = target.reverse_blade ? -impl_->config.blade_target : impl_->config.blade_target;
  return impl_->mower.SendMowerSpeed(target.blade && impl_->config.enable_blade ? duty : 0.F) && linked;
}
}  // namespace mower_comms
