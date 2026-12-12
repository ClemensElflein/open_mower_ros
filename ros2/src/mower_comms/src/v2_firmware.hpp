#pragma once

#include <string_view>

namespace mower_comms::v2_firmware {
/// Simulator firmware identifier for yaw feedback in radians per second.
inline constexpr std::string_view simulator_si = "1.0.0-simulation";
/// Simulator firmware identifier for yaw encoded as half the wheel-speed difference.
inline constexpr std::string_view simulator_raw = "1.1.0-simulation";

/// Check the exact release tags supported by the V2 wire adapter.
inline bool released(std::string_view version) {
  return version == "v1.4.0" || version == "v1.4.1" || version == "v1.4.2" || version == "v1.4.3" ||
      version == "v1.5.0";
}

/// Recognize the pinned firmware build by its description or commit ID.
inline bool pinned(std::string_view version) {
  return version == "v1.5.0-9-g1193063" || version == "1193063" ||
      version == "1193063db99987aae0f03807bce51d20573d8c6b";
}
enum class WheelYaw { Unknown, RadiansPerSecond, HalfWheelSpeedDifference };

/// Select the wheel yaw representation only for a known firmware and variant pairing.
inline WheelYaw wheel_yaw(std::string_view firmware, std::string_view variant) {
  if (variant == "Simulation") {
    if (firmware == simulator_si) return WheelYaw::RadiansPerSecond;
    if (firmware == simulator_raw) return WheelYaw::HalfWheelSpeedDifference;
  } else if (released(firmware) || pinned(firmware)) {
    return WheelYaw::HalfWheelSpeedDifference;
  }
  return WheelYaw::Unknown;
}
}  // namespace mower_comms::v2_firmware
