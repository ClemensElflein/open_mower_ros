#pragma once

#include <array>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <openmower_interfaces/msg/hardware_telemetry.hpp>
#include <xbot-service-interface/XbotServiceInterface.hpp>

#include "authority.hpp"
#include "power.hpp"

namespace mower_comms {
struct Settings {
  /// Declare and validate the supervisor's profile, link, calibration and device parameters.
  explicit Settings(rclcpp::Node& node);
  std::string profile, bind_ip, peer_ip, firmware_variant, input_config_file, emergency_latch_file;
  std::string base_frame, imu_frame, gps_frame;
  bool commissioned{}, enable_blade{}, blade_reversible{}, motor_temperature_required{}, motor_temperature_available{};
  bool enable_gps{}, enable_bms{}, enable_input{}, gps_absolute{}, gps_datum_set{}, gps_nmea{};
  double wheel_distance{}, ticks_per_meter{}, linear_per_duty{}, angular_per_duty{}, blade_target{};
  double battery_low{}, battery_full{}, battery_critical_low{}, battery_critical_high{}, dock_voltage{}, motor_hot{}, motor_cold{};
  int motor_temperature_timeout_ms{};
  double battery_empty{}, charge_voltage{}, charge_current{}, charge_termination_current{}, charge_precharge_current{};
  double system_current{};
  int charge_recharge_voltage{};
  bool power_log_debug{};
  int gps_baudrate{}, gps_uart{};
  double gps_datum_lat{}, gps_datum_lon{}, gps_datum_height{}, max_gps_accuracy{};
  std::vector<int64_t> axis_remap;
};

struct EscReading {
  Clock::time_point time{};
  openmower_interfaces::msg::EscTelemetry values{};
};

struct Samples {
  std::array<bool, 16> claimed{};
  uint64_t generation{};
  bool peers_match{}, compatible{}, v1_esc_matches{};
  std::string firmware, robot_variant;
  Clock::time_point emergency_time{}, left_time{}, right_time{}, blade_time{}, rpm_time{}, rain_time{}, motor_temperature_time{};
  uint16_t emergency{};
  bool left_ok{}, right_ok{}, blade_ok{}, rain{};
  std::array<openmower_interfaces::msg::EscTelemetry, 3> esc;
  std::array<EscReading, 3> v1_esc;
  std::array<uint32_t, 2> wheel_ticks{};
  Clock::time_point wheel_ticks_time{};
  PowerReading power;
  PackReading pack;
  openmower_interfaces::msg::BmsTelemetry bms{};
  uint64_t power_generation{}, pack_generation{};
  double blade_rpm{std::numeric_limits<double>::quiet_NaN()};
  double motor_temperature{std::numeric_limits<double>::quiet_NaN()};
};

struct ChannelState {
  /// Track claim changes and invalidate readings from a disconnected or reclaimed service.
  void connected(uint16_t id, bool connected);
  /// Copy the current sample set under its mutex.
  Samples get();
  std::mutex mutex;
  Samples samples;
};

class Channels {
 public:
  /// Start the configured xbot clients and their ROS nodes using the supplied transport.
  Channels(rclcpp::Node& supervisor, const Settings& settings, ChannelState& state, xbot::serviceif::Context context);
  /// Release the channel clients and their discovery observer.
  ~Channels();
  /// Return the child nodes to register with the ROS executor.
  std::vector<rclcpp::Node::SharedPtr> nodes() const;
  /// Poll firmware compatibility and optional pack identity outside the control loop.
  void refresh_metadata();
  /// Send the emergency heartbeat only when discovery identifies one consistent peer.
  void heartbeat(bool clear, bool incompatible);
  /// Send drive and blade demand, substituting zero on endpoint mismatch. Return link and blade-send
  /// success.
  bool send_target(Target target);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace mower_comms
