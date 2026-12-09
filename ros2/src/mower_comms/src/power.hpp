#pragma once

#include <cmath>
#include <limits>
#include <optional>

#include "authority.hpp"

namespace mower_comms {
inline constexpr double unknown_voltage = std::numeric_limits<double>::quiet_NaN();
struct PowerReading {
  Clock::time_point time{};
  double battery_adc{unknown_voltage}, battery_charger{unknown_voltage};
  double contact_adc{unknown_voltage}, contact_charger{unknown_voltage};
  double charging_current{unknown_voltage}, percentage{unknown_voltage};
  bool charger_enabled{};
};

struct PackReading {
  Clock::time_point time{};
  double voltage{unknown_voltage};
};

enum class PowerSource { Unknown, BoardAdc, SmartPack, Charger };
struct VoltageReading {
  double value{unknown_voltage};
  PowerSource source{PowerSource::Unknown};
  Clock::time_point time{};
};

bool valid_voltage(double voltage);
bool fresh_power(const PowerReading& board, Clock::time_point now);
VoltageReading battery_voltage(const PowerReading& board, const PackReading& pack, Clock::time_point now, bool v1);
VoltageReading contact_voltage(const PowerReading& board, Clock::time_point now, bool v1);
bool charging(const PowerReading& board, Clock::time_point now);
const char* power_source_name(PowerSource source);

struct BatteryCondition {
  bool low{}, critical{}, full{};
};

class BatteryGuard {
 public:
  BatteryGuard(double critical, double empty, double full) : critical_(critical), empty_(empty), full_(full) {}
  BatteryCondition update(VoltageReading reading, Clock::time_point now);
  void reset();

 private:
  double critical_, empty_, full_;
  Clock::time_point window_start_{};
  double maximum_{};
  bool filtered_low_{};
};

// A BMS transport claim can survive a removed pack. Fresh pack telemetry is
// required in addition to the claim, and a delayed identity RPC may only update
// the same observed pack generation that issued the request.
class PackEpoch {
 public:
  void claim(bool connected);
  bool observe(double voltage, Clock::time_point sample);
  bool expire(Clock::time_point now);
  std::optional<uint64_t> request(Clock::time_point now) const;
  bool accepts(uint64_t generation, Clock::time_point now) const;
  void replacement();

 private:
  Clock::time_point live_{};
  uint64_t generation_{};
  bool claimed_{};
};
}  // namespace mower_comms
