// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef MOWER_MSGS_BATTERY_H
#define MOWER_MSGS_BATTERY_H

#include <cmath>
#include <limits>

namespace mower_msgs {

/// @return true if a voltage sample and both thresholds can produce an estimate.
inline bool BatteryFractionInputsValid(const double voltage, const double empty, const double full) {
  return std::isfinite(voltage) && std::isfinite(empty) && std::isfinite(full) && empty >= 0.0 && full > empty;
}

/// Estimate Power.battery_pct in [0, 1]. An unset threshold or invalid sample must never imply a full pack,
/// so invalid inputs fall back to 0 where a number is expected.
inline double BatteryFractionFromVoltage(double voltage, double empty, double full) {
  if (!BatteryFractionInputsValid(voltage, empty, full)) {
    return 0.0;
  }
  if (voltage <= empty) return 0.0;
  if (voltage >= full) return 1.0;
  return (voltage - empty) / (full - empty);
}

/// The same estimate for a value that is published as Power.battery_pct, where NaN means "unavailable":
/// invalid inputs return NaN instead of claiming an empty pack. A valid empty reading is 0.
inline float BatteryFractionOrNaN(double voltage, double empty, double full) {
  if (!BatteryFractionInputsValid(voltage, empty, full)) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return static_cast<float>(BatteryFractionFromVoltage(voltage, empty, full));
}

}  // namespace mower_msgs

#endif  // MOWER_MSGS_BATTERY_H
