#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <limits>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <xbot-service-interface/XbotServiceInterface.hpp>

#include "authority.hpp"

namespace mower_comms {
struct Settings {
  explicit Settings(rclcpp::Node& node);
  std::string profile, bind_ip, peer_ip, firmware_variant, input_config_file, emergency_latch_file;
  std::string base_frame, imu_frame, gps_frame;
  bool commissioned{}, enable_blade{}, enable_gps{}, enable_bms{}, enable_input{}, gps_absolute{}, gps_nmea{}, motor_temperature_required{};
  double wheel_distance{}, ticks_per_meter{}, linear_per_duty{}, angular_per_duty{}, blade_target{};
  double battery_low{}, battery_full{}, battery_critical_low{}, battery_critical_high{}, dock_voltage{}, motor_hot{}, motor_cold{};
  int motor_temperature_timeout_ms{};
  double battery_empty{}, charge_voltage{}, charge_current{}, charge_termination_current{}, charge_precharge_current{};
  int gps_baudrate{}, gps_uart{};
  std::vector<int64_t> axis_remap;
};

struct Samples {
  std::array<bool, 16> claimed{};
  uint64_t generation{};
  bool peers_match{}, compatible{};
  std::string firmware, robot_variant;
  Clock::time_point emergency_time{}, power_time{}, left_time{}, right_time{}, blade_time{}, rpm_time{}, rain_time{}, motor_temperature_time{};
  uint16_t emergency{};
  bool left_ok{}, right_ok{}, blade_ok{}, charging{}, rain{};
  double battery_voltage{std::numeric_limits<double>::quiet_NaN()};
  double charge_voltage{std::numeric_limits<double>::quiet_NaN()};
  double blade_rpm{std::numeric_limits<double>::quiet_NaN()};
  double motor_temperature{std::numeric_limits<double>::quiet_NaN()};
};

struct ChannelState {
  void connected(uint16_t id, bool connected);
  Samples get();
  std::mutex mutex;
  Samples samples;
};

class Channels {
 public:
  Channels(rclcpp::Node& supervisor, const Settings& settings, ChannelState& state, xbot::serviceif::Context context);
  ~Channels();
  std::vector<rclcpp::Node::SharedPtr> nodes() const;
  void refresh_metadata();
  void heartbeat(bool clear, bool incompatible);
  void send_target(Target target);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace mower_comms
