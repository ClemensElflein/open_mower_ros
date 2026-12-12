#pragma once

#include <array>
#include <chrono>
#include <string>
#include <string_view>

#include "ll_datatypes.h"

namespace openmower::v1 {
using namespace std::chrono_literals;

enum class EscKind { mini, xesc2040, yfr4 };
struct EscConfig {
  std::string port;
  EscKind kind{EscKind::mini};
  bool reverse{};
  double max_duty{1.0};
  unsigned motor_pole_pairs{};
  std::array<uint8_t, 8> hall_table{};
  float motor_current_limit{};
  float acceleration{};
  bool has_motor_temp{};
  float min_motor_temp{};
  float max_motor_temp{};
  float min_pcb_temp{};
  float max_pcb_temp{};
};

struct Config {
  std::string bind_ip{"127.0.0.1"};
  std::string client_ip{"127.0.0.1"};
  std::string robot_variant{"openmower-v1"};
  std::string board_port;
  std::string gps_port;
  unsigned gps_baudrate{921600};
  bool gps_wheel_aiding{};
  unsigned gps_wheel_tick_divisor{10};
  bool cover_ui{};
  bool commissioned{};
  bool enable_blade{};
  double wheel_distance_m{};
  double wheel_ticks_per_m{};
  double blade_duty{0.4};
  double battery_low_voltage{};
  std::chrono::milliseconds board_startup{5s};
  std::chrono::milliseconds esc_startup{1s};
  std::chrono::milliseconds board_timeout{1s};
  std::chrono::milliseconds esc_timeout{300ms};
  std::chrono::milliseconds drive_timeout{1s};
  std::chrono::milliseconds blade_timeout{1s};
  std::chrono::milliseconds heartbeat_timeout{1s};
  ll_high_level_config board_settings{};
  EscConfig left;
  EscConfig right{.reverse = true};
  EscConfig blade;
};

/// Load key=value settings or throw on invalid entries, unknown keys or conflicting ports.
Config load_config(const std::string& path);
}  // namespace openmower::v1
