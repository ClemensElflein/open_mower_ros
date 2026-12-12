#include "authority.hpp"
#include "channels.hpp"
#include "v2_firmware.hpp"
#include "wire_peer.hpp"

#include <arpa/inet.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <openmower_interfaces/msg/actuator_command.hpp>
#include <openmower_interfaces/msg/hardware_status.hpp>
#include <openmower_interfaces/srv/acknowledge_emergency.hpp>

#include "EmergencyServiceInterfaceBase.hpp"
#include "service_ids.h"

namespace mower_comms {
namespace {
using ActuatorCommand = openmower_interfaces::msg::ActuatorCommand;
using HardwareStatus = openmower_interfaces::msg::HardwareStatus;
using openmower_interfaces::msg::BmsTelemetry;
using openmower_interfaces::msg::ChargerTelemetry;
using openmower_interfaces::msg::EscTelemetry;
using openmower_interfaces::msg::HardwareTelemetry;
using AcknowledgeEmergency = openmower_interfaces::srv::AcknowledgeEmergency;
using namespace xbot::service_ids;

/// Test whether an observation exists and lies within its steady-clock age limit.
bool fresh(Clock::time_point stamp, Clock::time_point now, Clock::duration max_age) {
  return stamp != Clock::time_point{} && stamp <= now && now - stamp < max_age;
}

/// Require all core service claims needed by the supervisor.
bool safety_services_claimed(const Samples& sample) {
  return sample.claimed[META] && sample.claimed[EMERGENCY] && sample.claimed[DIFF_DRIVE] && sample.claimed[MOWER] &&
      sample.claimed[POWER] && sample.claimed[IMU] && sample.claimed[HIGH_LEVEL];
}

/// Combine fresh ESC status, encoder counts and any matching V1 controller measurements.
EscTelemetry esc_telemetry(const Samples& sample, size_t index, Clock::time_point now, bool linked) {
  EscTelemetry result;
  result.current = result.rpm = result.temperature_pcb = result.temperature_motor = NAN;
  const auto status_time = std::array{sample.left_time, sample.right_time, sample.blade_time}[index];
  if (!linked || !fresh(status_time, now, index == 2 ? 1500ms : 700ms)) return result;
  const auto& reported = sample.esc[index];
  result.status_valid = reported.status_valid;
  result.status = reported.status;
  if (reported.status == EscTelemetry::DISCONNECTED) return result;  // Xbot disconnected, no live ESC observations.
  result = reported;
  if (index < 2 && fresh(sample.wheel_ticks_time, now, 700ms)) {
    result.ticks_valid = true;
    result.ticks = sample.wheel_ticks[index];
  }
  const auto& extension = sample.v1_esc[index];
  if (sample.v1_esc_matches && fresh(extension.time, now, 700ms)) {
    if (extension.values.ticks_valid) {
      result.ticks_valid = true;
      result.ticks = extension.values.ticks;
    }
    result.fault_valid = extension.values.fault_valid;
    result.fault = extension.values.fault;
    result.rpm = extension.values.rpm;
    result.temperature_motor = extension.values.temperature_motor;
  }
  return result;
}

/// Map available power fields into telemetry, marking missing measurements as NaN.
ChargerTelemetry charger_telemetry(const PowerReading& reading, bool available) {
  ChargerTelemetry result;
  result.available = available;
  result.charger_enabled_valid = available && reading.charger_enabled_valid;
  result.charger_enabled = available && reading.charger_enabled;
  result.status = available ? reading.charging_status : std::string{};
  result.charge_voltage = available ? reading.contact_charger : NAN;
  result.charge_voltage_adc = available ? reading.contact_adc : NAN;
  result.charge_current = available ? reading.charging_current : NAN;
  result.battery_voltage = available ? reading.battery_charger : NAN;
  result.battery_voltage_adc = available ? reading.battery_adc : NAN;
  result.battery_percentage = available ? reading.percentage : NAN;
  result.dcdc_input_current = available ? reading.dcdc_input_current : NAN;
  result.charger_input_current = available ? reading.charger_input_current : NAN;
  return result;
}

/// Expose pack telemetry only while the link and voltage sample are current.
BmsTelemetry bms_telemetry(const Samples& sample, Clock::time_point now, bool linked) {
  if (linked && fresh_pack(sample.pack, now)) return sample.bms;
  BmsTelemetry result;
  result.voltage = result.current = result.relative_state_of_charge = NAN;
  result.remaining_capacity = result.full_charge_capacity = result.temperature = NAN;
  return result;
}

/// Expand firmware reason bits into human-readable emergency diagnostics.
std::string emergency_description(uint16_t value) {
  const std::pair<uint16_t, const char*> explanations[]{
    {EmergencyReason::LATCH, "latched"}, {EmergencyReason::STOP, "stop pressed"},
    {EmergencyReason::LIFT, "lift or tilt"}, {EmergencyReason::LIFT_MULTIPLE, "multiple lift inputs"},
    {EmergencyReason::COLLISION, "collision"}, {EmergencyReason::COLLISION_MULTIPLE, "multiple collisions"},
    {EmergencyReason::HIGH_LEVEL, "high-level emergency"}, {EmergencyReason::TIMEOUT_INPUTS, "input state unknown"},
    {EmergencyReason::TIMEOUT_HIGH_LEVEL, "application heartbeat lost"}, {EmergencyReason::SERVICE_NOT_READY, "service not ready"},
    {EmergencyReason::FIRMWARE_INCOMPATIBLE, "incompatible firmware"},
    {EmergencyReason::MOWER_RPM_TIMEOUT, "blade feedback timed out"}, {EmergencyReason::MOWER_RPM_LIMIT, "blade RPM limit"},
  };
  std::string text;
  for (const auto& [bit, label] : explanations) {
    if (!(value & bit)) continue;
    if (!text.empty()) text += ", ";
    text += label;
    value &= static_cast<uint16_t>(~bit);
  }
  if (value) {
    if (!text.empty()) text += ", ";
    text += "unrecognized emergency bits " + std::to_string(value);
  }
  return text;
}

class Supervisor final {
 public:
  /// Wire command intake, latch acknowledgement and status publication to shared hardware state.
  Supervisor(rclcpp::Node::SharedPtr node, const Settings& config, ChannelState& shared, Channels& channels)
      : node_(std::move(node)), config_(config), shared_(shared), channels_(channels),
        authority_(config.emergency_latch_file, config.commissioned),
        battery_guard_(config.battery_critical_low > 0 ? config.battery_critical_low :
            config.battery_low > 0 ? config.battery_low : config.battery_empty,
            config.battery_empty > 0 ? config.battery_empty : config.battery_low, config.battery_full),
        status_(node_->create_publisher<HardwareStatus>("hardware/status", rclcpp::QoS(1).transient_local())),
        telemetry_(node_->create_publisher<HardwareTelemetry>("hardware/telemetry", rclcpp::QoS(1).transient_local())),
        diagnostics_(node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10)),
        command_(node_->create_subscription<ActuatorCommand>("hardware/command", rclcpp::QoS(1).best_effort().durability_volatile(),
            [this](const ActuatorCommand& msg) { command(msg); })),
        ack_(node_->create_service<AcknowledgeEmergency>("hardware/acknowledge",
            [this](const std::shared_ptr<AcknowledgeEmergency::Request> req, std::shared_ptr<AcknowledgeEmergency::Response> reply) {
              std::scoped_lock lock(mutex_);
              reply->accepted = authority_.acknowledge(req->session_id, Clock::now());
              reply->reason = reply->accepted ? "Acknowledgement requested" : "A fresh, cleared cause and a latched emergency are required";
            })) {}

  /// Persist pending latch changes outside the control lock and record the cutoff on release.
  void store_latch(std::stop_token stop) {
    while (!stop.stop_requested()) {
      std::optional<bool> request;
      {
        std::scoped_lock lock(mutex_);
        request = authority_.storage_request();
      }
      if (request) {
        const bool ok = authority_.persist(*request);
        std::scoped_lock lock(mutex_);
        authority_.storage_complete(*request, ok, Clock::now());
        if (!*request && ok && !authority_.latched()) {
          last_command_session_ = authority_.session();
          last_command_stamp_ = node_->now().nanoseconds();
        }
      } else {
        std::this_thread::sleep_for(20ms);
      }
    }
  }

  /// Evaluate live hardware evidence, apply command permits and publish status until shutdown.
  void run(std::stop_token stop) {
    Clock::time_point next_heartbeat{}, next_diagnostic{}, next_telemetry{};
    while (!stop.stop_requested() && rclcpp::ok()) {
      const auto sample = shared_.get();
      std::unique_lock lock(mutex_);
      const auto now = Clock::now();
      const bool online = sample.peers_match && sample.compatible && safety_services_claimed(sample);
      constexpr uint16_t unclear = EmergencyReason::SERVICE_NOT_READY | EmergencyReason::TIMEOUT_INPUTS |
          EmergencyReason::TIMEOUT_HIGH_LEVEL | EmergencyReason::FIRMWARE_INCOMPATIBLE;
      constexpr uint16_t physical_causes = EmergencyReason::STOP | EmergencyReason::LIFT | EmergencyReason::LIFT_MULTIPLE |
          EmergencyReason::COLLISION | EmergencyReason::COLLISION_MULTIPLE | EmergencyReason::MOWER_RPM_TIMEOUT |
          EmergencyReason::MOWER_RPM_LIMIT | EmergencyReason::HIGH_LEVEL;
      const bool emergency_sample = fresh(sample.emergency_time, now, 1500ms);
      const bool v1 = config_.profile == "v1";
      const bool power_sample = fresh_power(sample.power, now);
      const auto battery = battery_voltage(sample.power, sample.pack, now, v1);
      const auto contact = contact_voltage(sample.power, now, v1);
      if (sample.power_generation != power_generation_ ||
          ((battery.source == PowerSource::SmartPack || battery_source_ == PowerSource::SmartPack) &&
              sample.pack_generation != pack_generation_)) battery_guard_.reset();
      power_generation_ = sample.power_generation;
      pack_generation_ = sample.pack_generation;
      battery_source_ = battery.source;
      const auto battery_condition = battery_guard_.update(online && power_sample ? battery : VoltageReading{}, now);
      const auto emergency = observe_emergency(sample.emergency, physical_causes, unclear,
          EmergencyReason::LATCH, emergency_sample);
      const bool wheel_feedback = fresh(sample.left_time, now, 700ms) && fresh(sample.right_time, now, 700ms) &&
          sample.left_ok && sample.right_ok;
      const bool blade_feedback = fresh(sample.blade_time, now, 1500ms) && fresh(sample.rpm_time, now, 1500ms) &&
          sample.blade_ok && std::isfinite(sample.blade_rpm);
      HardwareStatus msg;
      msg.header.stamp = node_->now();
      msg.header.frame_id = config_.base_frame;
      msg.profile = config_.profile;
      msg.online = online && power_sample && valid_voltage(battery.value) && emergency_sample;
      msg.emergency_known = sample.peers_match && sample.claimed[EMERGENCY] && emergency.known;
      msg.emergency_active = sample.peers_match && sample.claimed[EMERGENCY] && emergency.active;
      msg.emergency_reason = emergency_sample ? emergency_description(sample.emergency) : "Emergency feedback unavailable";
      const auto timing = blade_timing(v1, sample.firmware, sample.robot_variant);
      msg.blade_power_available = config_.enable_blade && config_.blade_target != 0. && sample.compatible && timing.has_value();
      msg.blade_reversible = msg.blade_power_available && config_.blade_reversible;
      if (timing) {
        msg.blade_rest_hold_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            timing->power_hold + timing->rpm_delay).count();
      }
      msg.blade_feedback_valid = msg.online && blade_feedback;
      msg.blade_rpm = msg.blade_feedback_valid ? sample.blade_rpm : std::numeric_limits<double>::quiet_NaN();
      msg.dock_contact = config_.dock_voltage > 0 && contact.value > config_.dock_voltage;
      msg.charging = charging(sample.power, now);
      const bool contact_known_during_failure = v1 || !charger_failure_reported(sample.power) ||
          (power_sample && std::isfinite(sample.power.contact_adc) && sample.power.contact_adc >= 0.0);
      msg.rain = fresh(sample.rain_time, now, 1500ms) && sample.rain;
      msg.battery_low = battery_condition.low;
      msg.battery_full = battery_condition.full;
      // The pinned YFR4 driver has no motor temperature reading. Its default
      // zero reaches the host through the shared V2 mower service.
      const bool temperature_supported =
          config_.motor_temperature_available && (v1 || sample.robot_variant != "YardForce-V4");
      const auto temperature = heat_.update(sample.motor_temperature,
          msg.online && sample.blade_ok && temperature_supported ? sample.motor_temperature_time : Clock::time_point{}, now,
          config_.motor_hot, config_.motor_cold, std::chrono::milliseconds(config_.motor_temperature_timeout_ms));
      msg.motor_hot = heat_.hot();

      if (generation_ != sample.generation) {
        generation_ = sample.generation;
        authority_.invalidate();
      }
      const auto authority_now = Clock::now();
      authority_.update({msg.online, msg.emergency_known, msg.emergency_active,
          emergency_sample && (sample.emergency & EmergencyReason::LATCH) != 0,
          wheel_feedback, msg.blade_power_available && blade_feedback && !msg.motor_hot && !msg.charging && !msg.dock_contact &&
              contact_known_during_failure &&
              (!config_.motor_temperature_required || temperature.has_value()),
          sample.emergency_time}, authority_now);
      msg.session_id = authority_.session();
      msg.emergency_latched = authority_.latched() || (emergency_sample && (sample.emergency & EmergencyReason::LATCH) != 0);
      msg.drive_ready = authority_.drive_ready();
      const bool storage_ok = authority_.storage_ok();
      auto target = authority_.target(authority_now);
      const bool clear = authority_.clear_requested(authority_now);
      lock.unlock();
      if (!storage_ok) msg.fault_code = "HARDWARE_EMERGENCY_STORAGE";
      else if (!sample.peers_match) msg.fault_code = "XBOT_PEER_UNAVAILABLE";
      else if (!sample.compatible) msg.fault_code = "XBOT_FIRMWARE_PENDING";
      else if (!msg.online || !msg.emergency_known) msg.fault_code = "HARDWARE_STATUS_STALE";
      else if (msg.emergency_latched || msg.emergency_active) msg.fault_code = "HARDWARE_EMERGENCY";
      else if (!wheel_feedback) msg.fault_code = "HARDWARE_DRIVE_FEEDBACK";
      else if (!authority_.commissioned()) msg.fault_code = "HARDWARE_UNCOMMISSIONED";
      else if (config_.enable_blade && !timing) msg.fault_code = "HARDWARE_BLADE_TIMING_UNVERIFIED";
      else if (config_.enable_blade && config_.blade_target == 0.) msg.fault_code = "HARDWARE_BLADE_DUTY_ZERO";
      else if (config_.enable_blade && config_.motor_temperature_required && !temperature) {
        msg.fault_code = "HARDWARE_MOTOR_TEMPERATURE_UNKNOWN";
      }
      if (now >= next_heartbeat || (clear && !last_clear_)) {
        channels_.heartbeat(clear, !sample.compatible && !sample.firmware.empty() && config_.profile == "v2");
        next_heartbeat = now + 500ms;
      }
      last_clear_ = clear;
      if (blade_session_ != msg.session_id || blade_timing_ != timing) {
        blade_session_ = msg.session_id;
        blade_timing_ = timing;
        blade_direction_.start_session(now, timing.value_or(BladeTiming{}));
        blade_request_id_ = 0;
      }
      if (blade_request_id_ != target.blade_request_id) {
        blade_request_id_ = target.blade_request_id;
        blade_request_since_ = now;
        blade_power_since_ = {};
      }
      const bool direction_wait = target.blade && msg.blade_reversible &&
          !blade_direction_.allow(target.reverse_blade, msg.blade_rpm, sample.rpm_time, now);
      if (direction_wait) {
        target.blade = false;
        if (msg.fault_code.empty()) msg.fault_code = "HARDWARE_BLADE_DIRECTION_WAIT";
      }
      const bool sent = channels_.send_target(target);
      const auto attempted_at = Clock::now();
      blade_direction_.observe_output(target, attempted_at);
      if (sent && target.blade && blade_power_since_ == Clock::time_point{}) blade_power_since_ = attempted_at;
      if (sent && msg.blade_feedback_valid && blade_request_id_ != 0) {
        msg.blade_request_id = blade_request_id_;
        if (direction_wait) {
          msg.blade_request_state = HardwareStatus::BLADE_DIRECTION_WAIT;
        } else if (target.blade) {
          msg.blade_request_state = HardwareStatus::BLADE_POWER_SENT;
          msg.blade_rpm_after_power = blade_direction_.measured_after(sample.rpm_time, blade_power_since_, now);
        } else if (blade_direction_.stopped(msg.blade_rpm, sample.rpm_time, blade_request_since_, now)) {
          msg.blade_request_state = HardwareStatus::BLADE_REST_CONFIRMED;
        }
      }
      status_->publish(msg);
      if (now >= next_telemetry) {
        HardwareTelemetry telemetry;
        telemetry.header = msg.header;
        const bool linked = sample.peers_match && sample.compatible;
        telemetry.left_esc = esc_telemetry(sample, 0, now, linked && sample.claimed[DIFF_DRIVE]);
        telemetry.right_esc = esc_telemetry(sample, 1, now, linked && sample.claimed[DIFF_DRIVE]);
        telemetry.mower_esc = esc_telemetry(sample, 2, now, linked && sample.claimed[MOWER]);
        if (!temperature_supported) telemetry.mower_esc.temperature_motor = NAN;
        telemetry.charger = charger_telemetry(sample.power, linked && sample.claimed[POWER] && power_sample);
        telemetry.bms = bms_telemetry(sample, now, linked && sample.claimed[BMS]);
        telemetry.emergency_reason_valid = linked && sample.claimed[EMERGENCY] && emergency_sample;
        if (telemetry.emergency_reason_valid) telemetry.emergency_reason_mask = sample.emergency;
        telemetry_->publish(telemetry);
        next_telemetry = now + 250ms;
      }
      if (now >= next_diagnostic || last_fault_ != msg.fault_code) {
        diagnostic(msg, sample, temperature.has_value(), battery, contact, battery_condition);
        last_fault_ = msg.fault_code;
        next_diagnostic = now + 1s;
      }
      std::this_thread::sleep_until(now + 50ms);
    }
    channels_.send_target({});
  }

 private:
  /// Validate session, frame and timestamp before projecting command age into steady time.
  void command(const ActuatorCommand& msg) {
    const rclcpp::Time stamp(msg.header.stamp, node_->get_clock()->get_clock_type());
    const auto arrival = Clock::now();
    const auto arrival_ros = node_->now();
    if (stamp.nanoseconds() <= 0 || stamp > arrival_ros ||
        (!msg.header.frame_id.empty() && msg.header.frame_id != config_.base_frame)) return;
    const auto issued_at_arrival = arrival - std::chrono::nanoseconds((arrival_ros - stamp).nanoseconds());
    const std::scoped_lock lock(mutex_);
    if (msg.session_id != authority_.session()) return;
    if (msg.session_id != last_command_session_) {
      last_command_session_ = msg.session_id;
      last_command_stamp_ = 0;
    }
    if (stamp.nanoseconds() <= last_command_stamp_) return;
    const Target requested{msg.enable_drive ? msg.twist.linear.x : 0,
        msg.enable_drive ? msg.twist.angular.z : 0,
        msg.enable_blade && config_.enable_blade && (!msg.reverse_blade || config_.blade_reversible),
        msg.reverse_blade, msg.blade_request_id};
    const auto processing = Clock::now();
    const auto processing_ros = node_->now();
    if (stamp > processing_ros) return;
    const auto issued_at_processing = processing - std::chrono::nanoseconds((processing_ros - stamp).nanoseconds());
    // Keep the earlier deadline if ROS time pauses or changes while the permit waits.
    const auto issued = std::min(issued_at_arrival, issued_at_processing);
    if (authority_.command(msg.session_id, msg.sequence, requested, issued, Clock::now())) {
      last_command_stamp_ = stamp.nanoseconds();
    }
  }

  /// Publish hardware faults, power sources and sensor availability as ROS diagnostics.
  void diagnostic(const HardwareStatus& status, const Samples& sample, bool temperature_known,
                  VoltageReading battery, VoltageReading contact, BatteryCondition battery_condition) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header = status.header;
    diagnostic_msgs::msg::DiagnosticStatus msg;
    msg.name = "OpenMower hardware";
    msg.hardware_id = sample.robot_variant.empty() ? config_.profile : sample.robot_variant;
    msg.level = status.fault_code.empty() ? msg.OK : status.emergency_latched ? msg.ERROR : msg.WARN;
    msg.message = status.fault_code.empty() ? "Hardware feedback ready" : status.fault_code;
    const auto add = [&msg](std::string key, std::string value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = std::move(key);
      item.value = std::move(value);
      msg.values.push_back(std::move(item));
    };
    if (config_.enable_gps && config_.profile == "v2") add("GNSS protocol", config_.gps_nmea ? "NMEA" : "UBX");
    add("firmware", sample.firmware.empty() ? "unknown" : sample.firmware);
    add("board firmware", config_.profile == "v1" ? "unknown" : sample.firmware);
    if (config_.profile == "v2" && !sample.firmware.empty() && sample.robot_variant != "Simulation" &&
        v2_firmware::wheel_yaw(sample.firmware, sample.robot_variant) == v2_firmware::WheelYaw::Unknown) {
      add("wheel yaw", "Install a supported V2 firmware build with a verified wheel-rate convention");
      if (status.fault_code.empty()) {
        msg.level = msg.WARN;
        msg.message = "V2 wheel yaw is unavailable for this firmware";
      }
    }
    add("emergency", status.emergency_reason);
    add("blade feedback", status.blade_feedback_valid ? "measured" : "unknown");
    if (status.fault_code == "HARDWARE_BLADE_TIMING_UNVERIFIED") {
      add("blade power", "Install firmware with verified standstill timing to enable mowing");
    } else if (status.fault_code == "HARDWARE_BLADE_DUTY_ZERO") {
      add("blade power", "Configure a nonzero blade duty to enable mowing");
    }
    add("motor temperature", temperature_known ? std::to_string(sample.motor_temperature) : "unknown");
    add("battery voltage", valid_voltage(battery.value) ? std::to_string(battery.value) : "unknown");
    add("battery voltage source", power_source_name(battery.source));
    add("battery voltage critical", battery_condition.critical ? "true" : "false");
    add("dock contact voltage", valid_voltage(contact.value) ? std::to_string(contact.value) : "unknown");
    add("dock contact voltage source", power_source_name(contact.source));
    add("charger status", sample.power.charging_status.empty() ? "unknown" : sample.power.charging_status);
    array.status.push_back(std::move(msg));
    diagnostics_->publish(array);
  }

  rclcpp::Node::SharedPtr node_;
  const Settings& config_;
  ChannelState& shared_;
  Channels& channels_;
  Authority authority_;
  TemperatureGuard heat_;
  BatteryGuard battery_guard_;
  PowerSource battery_source_{PowerSource::Unknown};
  uint64_t power_generation_{}, pack_generation_{};
  std::mutex mutex_;
  uint64_t generation_{};
  bool last_clear_{};
  std::string last_fault_, last_command_session_;
  int64_t last_command_stamp_{};
  BladeDirectionGuard blade_direction_;
  std::optional<BladeTiming> blade_timing_;
  uint64_t blade_request_id_{};
  Clock::time_point blade_request_since_{}, blade_power_since_{};
  std::string blade_session_;
  rclcpp::Publisher<HardwareStatus>::SharedPtr status_;
  rclcpp::Publisher<HardwareTelemetry>::SharedPtr telemetry_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<ActuatorCommand>::SharedPtr command_;
  rclcpp::Service<AcknowledgeEmergency>::SharedPtr ack_;
};
}  // namespace
}  // namespace mower_comms

/// Run xbot clients and ROS callbacks with dedicated supervision, metadata and latch workers.
int main(int argc, char** argv) {
  using namespace mower_comms;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mower_comms");
  try {
    const Settings settings(*node);
    ChannelState state;
    wire::peers.allow(ntohl(inet_addr(settings.peer_ip.c_str())),
                     settings.profile == "v1" ? xbot::service_ids::GPS : UINT16_MAX);
    auto context = xbot::serviceif::Start(false, settings.bind_ip);
    try {
      Channels channels(*node, settings, state, context);
      Supervisor supervisor(node, settings, state, channels);
      std::jthread safety([&supervisor](std::stop_token stop) { supervisor.run(stop); });
      std::jthread latch_storage([&supervisor](std::stop_token stop) { supervisor.store_latch(stop); });
      std::jthread metadata([&channels](std::stop_token stop) {
        while (!stop.stop_requested() && rclcpp::ok()) {
          channels.refresh_metadata();
          for (int step = 0; step < 20 && !stop.stop_requested(); ++step) std::this_thread::sleep_for(50ms);
        }
      });
      rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
      executor.add_node(node);
      for (auto& child : channels.nodes()) executor.add_node(child);
      executor.spin();
      safety.request_stop();
      metadata.request_stop();
      safety.join();
      metadata.join();
      latch_storage.request_stop();
      latch_storage.join();
      xbot::serviceif::Stop();
    } catch (...) {
      xbot::serviceif::Stop();
      throw;
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
}
