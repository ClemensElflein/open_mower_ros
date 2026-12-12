#include "config.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace openmower::v1 {
namespace {
using Values = std::map<std::string, std::string>;

/// Strip spaces, tabs and carriage returns around a configuration field.
std::string trim(std::string_view value) {
  const auto first = value.find_first_not_of(" \t\r");
  if (first == std::string_view::npos) return {};
  return std::string(value.substr(first, value.find_last_not_of(" \t\r") - first + 1));
}

/// Consume a key so that unrecognized entries remain visible after parsing.
std::string take(Values& values, const std::string& key, std::string fallback = {}) {
  const auto node = values.extract(key);
  return node.empty() ? fallback : node.mapped();
}

/// Parse a finite number within inclusive limits. A nonfinite fallback marks a required value.
double number(Values& values, const std::string& key, double fallback, double min, double max) {
  const auto value = take(values, key);
  if (value.empty() && std::isfinite(fallback)) return fallback;
  size_t end{};
  double result{};
  try { result = std::stod(value, &end); }
  catch (const std::exception&) { throw std::runtime_error("invalid or missing " + key); }
  if (end != value.size() || !std::isfinite(result) || result < min || result > max) {
    throw std::runtime_error("out of range " + key);
  }
  return result;
}

/// Read a bounded unsigned setting and reject fractional values.
unsigned integer(Values& values, const std::string& key, double fallback, unsigned min, unsigned max) {
  const double result = number(values, key, fallback, min, max);
  if (result != std::trunc(result)) throw std::runtime_error("expected integer " + key);
  return static_cast<unsigned>(result);
}

/// Consume a boolean written as lowercase true or false.
bool flag(Values& values, const std::string& key, bool fallback = false) {
  const auto value = take(values, key, fallback ? "true" : "false");
  if (value == "true") return true;
  if (value == "false") return false;
  throw std::runtime_error("expected true or false for " + key);
}

/// Read one controller's port, polarity and model-specific calibration limits.
EscConfig esc(Values& values, const std::string& name, bool reversed = false) {
  EscConfig out;
  out.port = take(values, name + ".port");
  out.reverse = flag(values, name + ".reverse", reversed);
  out.max_duty = number(values, name + ".max_duty", 1, 0.001, 1);
  out.motor_pole_pairs = integer(values, name + ".motor_pole_pairs", 0, 0, 100);
  out.has_motor_temp = flag(values, name + ".has_motor_temp");
  const auto type = take(values, name + ".type", "xesc_mini");
  if (type == "xesc_mini") return out;
  if (type == "xesc_2040") {
    out.kind = EscKind::xesc2040;
    for (size_t i = 0; i < out.hall_table.size(); ++i) {
      const auto key = name + ".hall_table_" + std::to_string(i);
      out.hall_table[i] = integer(values, key, NAN, 0, 255);
    }
    out.acceleration = number(values, name + ".acceleration", NAN, 0.001, 1000);
    out.min_motor_temp = number(values, name + ".min_motor_temp", NAN, -100, 200);
    out.max_motor_temp = number(values, name + ".max_motor_temp", NAN, out.min_motor_temp, 200);
  } else if (type == "xesc_yfr4") {
    out.kind = EscKind::yfr4;
  } else {
    throw std::runtime_error("unsupported ESC type for " + name);
  }
  out.motor_current_limit = number(values, name + ".motor_current_limit", NAN, 0.01, 100);
  out.min_pcb_temp = number(values, name + ".min_pcb_temp", NAN, -100, 200);
  out.max_pcb_temp = number(values, name + ".max_pcb_temp", NAN, out.min_pcb_temp, 200);
  return out;
}
}  // namespace

Config load_config(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot read configuration " + path);
  Values values;
  for (std::string line; std::getline(input, line);) {
    const auto content = trim(std::string_view(line).substr(0, line.find('#')));
    if (content.empty()) continue;
    const auto equals = content.find('=');
    if (equals == std::string::npos || !values.emplace(trim(std::string_view(content).substr(0, equals)),
        trim(std::string_view(content).substr(equals + 1))).second) {
      throw std::runtime_error("invalid or duplicate configuration entry " + content);
    }
  }
  if (input.bad()) throw std::runtime_error("could not read complete configuration " + path);
  Config out;
  out.bind_ip = take(values, "bind_ip", out.bind_ip);
  out.client_ip = take(values, "client_ip", out.client_ip);
  for (const auto& address : {out.bind_ip, out.client_ip}) {
    in_addr ip{};
    if (inet_pton(AF_INET, address.c_str(), &ip) != 1 || ip.s_addr == INADDR_ANY || IN_MULTICAST(ntohl(ip.s_addr))) {
      throw std::runtime_error("expected an explicit unicast IPv4 address");
    }
  }
  out.robot_variant = take(values, "robot_variant", out.robot_variant);
  if (out.robot_variant.empty() || out.robot_variant.size() > 49) throw std::runtime_error("invalid robot_variant");
  out.board_port = take(values, "board_port");
  out.gps_port = take(values, "gps_port");
  out.gps_baudrate = integer(values, "gps_baudrate", out.gps_baudrate, 9600, 921600);
  out.gps_wheel_aiding = flag(values, "gps_wheel_aiding");
  out.gps_wheel_tick_divisor = integer(values, "gps_wheel_tick_divisor", out.gps_wheel_tick_divisor, 1, 100000);
  if (out.gps_wheel_aiding && out.gps_port.empty()) throw std::runtime_error("GPS wheel aiding requires gps_port");
  out.cover_ui = flag(values, "cover_ui");
  out.commissioned = flag(values, "commissioned");
  out.enable_blade = flag(values, "enable_blade");
  out.wheel_distance_m = number(values, "wheel_distance_m", NAN, 0.01, 2);
  out.wheel_ticks_per_m = number(values, "wheel_ticks_per_m", NAN, 1, 10000000);
  out.blade_duty = number(values, "blade_duty", out.blade_duty, 0.001, 1);
  out.battery_low_voltage = number(values, "battery_low_voltage", 0, 0, 80);
  out.board_startup = std::chrono::milliseconds(integer(values, "board_startup_ms", out.board_startup.count(), 0, 10000));
  out.esc_startup = std::chrono::milliseconds(integer(values, "esc_startup_ms", out.esc_startup.count(), 0, 10000));

  auto& board = out.board_settings;
  board.options.dfp_is_5v = flag(values, "board.dfp_is_5v") ? OptionState::ON : OptionState::OFF;
  board.options.background_sounds = flag(values, "board.background_sounds") ? OptionState::ON : OptionState::OFF;
  board.options.ignore_charging_current = flag(values, "board.ignore_charging_current") ? OptionState::ON : OptionState::OFF;
  board.rain_threshold = integer(values, "board.rain_threshold", board.rain_threshold, 0, 65535);
  board.v_charge_cutoff = number(values, "board.v_charge_cutoff", board.v_charge_cutoff, 0, 80);
  board.i_charge_cutoff = number(values, "board.i_charge_cutoff", board.i_charge_cutoff, 0, 50);
  board.v_battery_cutoff = number(values, "board.v_battery_cutoff", board.v_battery_cutoff, 0, 80);
  board.v_battery_empty = number(values, "board.v_battery_empty", board.v_battery_empty, 0, 80);
  board.v_battery_full = number(values, "board.v_battery_full", board.v_battery_full, 0, 80);
  board.lift_period = integer(values, "board.lift_period", board.lift_period, 0, 65535);
  board.tilt_period = integer(values, "board.tilt_period", board.tilt_period, 0, 65535);
  board.shutdown_esc_max_pitch = integer(values, "board.shutdown_esc_max_pitch", board.shutdown_esc_max_pitch, 0, 255);
  board.volume = integer(values, "board.volume", board.volume, 0, 255);
  const auto language = take(values, "board.language", "en");
  if (language.size() != 2 || language.find_first_not_of("abcdefghijklmnopqrstuvwxyz") != std::string::npos) {
    throw std::runtime_error("expected two-letter board.language");
  }
  std::copy(language.begin(), language.end(), board.language);
  std::istringstream halls(take(values, "board.hall_inputs"));
  size_t index = 0;
  for (std::string token; std::getline(halls, token, ',');) {
    if (index == MAX_HALL_INPUTS) throw std::runtime_error("too many board.hall_inputs");
    bool active_low = !token.empty() && token[0] == '!';
    if (active_low) token.erase(0, 1);
    const auto mode = std::string_view("ILSU").find(token);
    if (token.size() != 1 || mode == std::string_view::npos) throw std::runtime_error("invalid board.hall_inputs");
    board.hall_configs[index++] = HallConfig(static_cast<HallMode>(mode), active_low);
  }
  out.left = esc(values, "left");
  out.right = esc(values, "right", true);
  out.blade = esc(values, "blade");
  if (out.board_port.empty() || out.left.port.empty() || out.right.port.empty()) {
    throw std::runtime_error("board_port, left.port and right.port are required");
  }
  std::set<std::string> ports;
  for (const auto& port : {out.board_port, out.left.port, out.right.port, out.blade.port, out.gps_port}) {
    if (!port.empty() && !ports.insert(port).second) throw std::runtime_error("duplicate device " + port);
  }
  if (!values.empty()) throw std::runtime_error("unknown configuration key " + values.begin()->first);
  return out;
}
}  // namespace openmower::v1
