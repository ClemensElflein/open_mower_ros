#include "power.hpp"

#include <algorithm>
#include <utility>

namespace mower_comms {
namespace {
/// Freshness limit for board and charger measurements.
constexpr auto power_age = 3s;
/// Maximum interval without a live pack voltage before the pack generation expires.
constexpr auto pack_age = 5s;
/// Lifetime of a confirmed battery identity without a successful RPC refresh.
constexpr auto identity_age = 5s;
/// Interval over which even the highest voltage must stay below the empty threshold.
constexpr auto battery_window = 20s;

/// Check a recorded timestamp against the current steady time and a strict age limit.
bool fresh(Clock::time_point time, Clock::time_point now, Clock::duration age) {
  return time != Clock::time_point{} && time <= now && now - time < age;
}
}  // namespace

bool charger_failure_reported(const PowerReading& board) {
  return board.charging_status == "Charger Not Found" || board.charging_status == "Comms Error";
}

void discard_failed_charger(PowerReading& board) {
  if (!charger_failure_reported(board)) return;
  // V2 continues to serialize the charger IC's cached readings during these
  // faults. Board ADC and DC/DC input current are independent measurements.
  board.battery_charger = board.contact_charger = board.charging_current = board.percentage =
      board.charger_input_current = unknown_voltage;
  board.charger_enabled = board.charger_enabled_valid = false;
}

bool valid_voltage(double voltage) { return std::isfinite(voltage) && voltage > 0; }

bool fresh_power(const PowerReading& board, Clock::time_point now) { return fresh(board.time, now, power_age); }
bool fresh_pack(const PackReading& pack, Clock::time_point now) { return fresh(pack.time, now, pack_age); }

VoltageReading battery_voltage(const PowerReading& board, const PackReading& pack, Clock::time_point now, bool v1) {
  if (fresh_power(board, now) && valid_voltage(board.battery_adc)) return {board.battery_adc, PowerSource::BoardAdc, board.time};
  if (v1) return {};
  if (fresh_pack(pack, now) && valid_voltage(pack.voltage)) return {pack.voltage, PowerSource::SmartPack, pack.time};
  if (fresh_power(board, now) && valid_voltage(board.battery_charger)) return {board.battery_charger, PowerSource::Charger, board.time};
  return {};
}

VoltageReading contact_voltage(const PowerReading& board, Clock::time_point now, bool v1) {
  if (!fresh_power(board, now)) return {};
  if (valid_voltage(board.contact_adc)) return {board.contact_adc, PowerSource::BoardAdc, board.time};
  if (!v1 && valid_voltage(board.contact_charger)) return {board.contact_charger, PowerSource::Charger, board.time};
  return {};
}

bool charging(const PowerReading& board, Clock::time_point now) {
  return fresh_power(board, now) && board.charger_enabled && std::isfinite(board.charging_current) && board.charging_current > 0.05;
}

const char* power_source_name(PowerSource source) {
  switch (source) {
    case PowerSource::BoardAdc: return "board ADC";
    case PowerSource::SmartPack: return "smart pack";
    case PowerSource::Charger: return "charger";
    default: return "unknown";
  }
}

BatteryCondition BatteryGuard::update(VoltageReading reading, Clock::time_point now) {
  if (!valid_voltage(reading.value)) {
    reset();
    return {};
  }
  if (window_start_ == Clock::time_point{} || now < window_start_) {
    reset();
    window_start_ = now;
  }
  maximum_ = std::max(maximum_, reading.value);
  if (reading.value >= empty_) filtered_low_ = false;
  if (now - window_start_ >= battery_window) {
    filtered_low_ = empty_ > 0 && maximum_ < empty_;
    window_start_ = now;
    maximum_ = 0;
  }
  const bool critical = critical_ > 0 && reading.value < critical_;
  return {critical || filtered_low_, critical, full_ > 0 && reading.value > full_};
}

void BatteryGuard::reset() {
  window_start_ = {};
  maximum_ = 0;
  filtered_low_ = false;
}

void PackEpoch::claim(bool connected) {
  claimed_ = connected;
  replacement();
}

bool PackEpoch::observe(double voltage, Clock::time_point sample) {
  if (!claimed_ || sample <= observed_after_) return false;
  bool changed = expire(sample);
  if (!valid_voltage(voltage)) {
    if (live_ != Clock::time_point{}) {
      replacement();
      changed = true;
    }
  } else if (sample >= live_) {
    live_ = sample;
  }
  return changed;
}

bool PackEpoch::expire(Clock::time_point now) {
  if (live_ == Clock::time_point{} || now < live_ || fresh(live_, now, pack_age)) return false;
  replacement();
  return true;
}

std::optional<uint64_t> PackEpoch::request(Clock::time_point now) const {
  if (!claimed_ || !fresh(live_, now, pack_age)) return std::nullopt;
  return generation_;
}

bool PackEpoch::accepts(uint64_t generation, Clock::time_point now) const { return request(now) == generation; }

void PackEpoch::replacement(Clock::time_point observed_after) {
  live_ = {};
  observed_after_ = observed_after;
  ++generation_;
}
PackIdentity::Result PackIdentity::confirm(std::string response, Clock::time_point now) {
  if (response.empty()) {
    clear();
    return Result::Absent;
  }
  const auto& expected = candidate_.empty() ? value_ : candidate_;
  if (!expected.empty() && response != expected) {
    value_.clear();
    confirmed_ = {};
    candidate_ = std::move(response);
    return Result::RequireSample;
  }
  candidate_.clear();
  confirmed_ = now;
  if (response == value_) return Result::Unchanged;
  value_ = std::move(response);
  return Result::Publish;
}

bool PackIdentity::expire(Clock::time_point now) {
  if (value_.empty() || fresh(confirmed_, now, identity_age)) return false;
  candidate_ = std::exchange(value_, {});
  confirmed_ = {};
  return true;
}

void PackIdentity::clear() {
  value_.clear();
  candidate_.clear();
  confirmed_ = {};
}
}  // namespace mower_comms
