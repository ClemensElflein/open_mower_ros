// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef MOWER_MSGS_BATTERY_H
#define MOWER_MSGS_BATTERY_H

#include <cmath>

namespace mower_msgs {

/// Estimate Power.battery_pct in [0, 1]. An unset threshold or invalid sample must never imply a full pack.
inline double BatteryFractionFromVoltage(double voltage, double empty, double full) {
  if (!std::isfinite(voltage) || !std::isfinite(empty) || !std::isfinite(full) || empty < 0.0 || full <= empty) {
    return 0.0;
  }
  if (voltage <= empty) return 0.0;
  if (voltage >= full) return 1.0;
  return (voltage - empty) / (full - empty);
}

}  // namespace mower_msgs

#endif  // MOWER_MSGS_BATTERY_H
