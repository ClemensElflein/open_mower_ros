#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <string>

#include "authority.hpp"

namespace mower_comms {
/// Missing measurement sentinel for floating-point power telemetry.
inline constexpr double unknown_voltage = std::numeric_limits<double>::quiet_NaN();
struct PowerReading {
  Clock::time_point time{};
  double battery_adc{unknown_voltage}, battery_charger{unknown_voltage};
  double contact_adc{unknown_voltage}, contact_charger{unknown_voltage};
  double charging_current{unknown_voltage}, percentage{unknown_voltage};
  bool charger_enabled{};
  bool charger_enabled_valid{};
  double dcdc_input_current{unknown_voltage}, charger_input_current{unknown_voltage};
  std::string charging_status;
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

/// Recognize board status strings that signal a missing or unreachable charger.
bool charger_failure_reported(const PowerReading& board);
/// Clear cached charger readings on failure while preserving independent board measurements.
void discard_failed_charger(PowerReading& board);
/// Require a positive, finite voltage.
bool valid_voltage(double voltage);
/// Check the age of the latest board power transaction.
bool fresh_power(const PowerReading& board, Clock::time_point now);
/// Check the age of the latest smart battery sample.
bool fresh_pack(const PackReading& pack, Clock::time_point now);
/// Prefer fresh board ADC voltage, with smart pack and charger fallbacks on V2.
VoltageReading battery_voltage(const PowerReading& board, const PackReading& pack, Clock::time_point now, bool v1);
/// Select fresh dock contact voltage from the ADC or, on V2, the charger.
VoltageReading contact_voltage(const PowerReading& board, Clock::time_point now, bool v1);
/// Require a fresh enabled charger reporting more than 50 mA.
bool charging(const PowerReading& board, Clock::time_point now);
/// Return a diagnostic label for the selected voltage source.
const char* power_source_name(PowerSource source);

struct BatteryCondition {
  bool low{}, critical{}, full{};
};

class BatteryGuard {
 public:
  /// Set critical, empty and full voltage thresholds. Zero disables the corresponding check.
  BatteryGuard(double critical, double empty, double full) : critical_(critical), empty_(empty), full_(full) {}
  /// Evaluate immediate critical and full limits and filter low voltage over a sustained interval.
  BatteryCondition update(VoltageReading reading, Clock::time_point now);
  /// Discard the current voltage window and filtered low state.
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
  /// Begin a new pack generation when the BMS connection changes.
  void claim(bool connected);
  /// Track live pack voltage and report whether expiry or invalid voltage changed the generation.
  bool observe(double voltage, Clock::time_point sample);
  /// Retire a stale pack once and report whether a live generation ended.
  bool expire(Clock::time_point now);
  /// Return the generation to attach to a device-info RPC only while pack data is fresh.
  std::optional<uint64_t> request(Clock::time_point now) const;
  /// Check that an RPC result still belongs to the live pack.
  bool accepts(uint64_t generation, Clock::time_point now) const;
  /// Invalidate outstanding responses and require a sample newer than the supplied cutoff.
  void replacement(Clock::time_point observed_after = {});

 private:
  Clock::time_point live_{}, observed_after_{};
  uint64_t generation_{};
  bool claimed_{};
};
// Identity can go stale while voltage telemetry remains healthy. A change
// reported by the RPC requires a fresh voltage sample and confirmation in the
// new PackEpoch before the new identity can be published.
class PackIdentity {
 public:
  enum class Result { Unchanged, Publish, RequireSample, Absent };
  /// Classify an identity reply, requiring confirmation after a change of pack.
  Result confirm(std::string response, Clock::time_point now);
  /// Withdraw a stale identity but retain it for comparison on the next reply.
  bool expire(Clock::time_point now);
  /// Forget both confirmed and tentative pack identities.
  void clear();
  /// Borrow the confirmed identity, or an empty string when unavailable.
  const std::string& value() const { return value_; }

 private:
  std::string value_, candidate_;
  Clock::time_point confirmed_{};
};
}  // namespace mower_comms
