#pragma once

#include <cstdint>
#include <string_view>

#include "service_ids.h"

namespace mower_comms::released_v2 {
/// Map compatible v1.4.x and v1.5.0 service schemas to parser versions. Zero means no mapping.
inline uint32_t current_version(uint16_t id, std::string_view type, uint32_t version) {
  using namespace xbot::service_ids;
  if (id == META && type == "MetaService" && version == 1) return 2;
  if (id == DIFF_DRIVE && type == "DiffDriveService" && version == 1) return 2;
  if (id == MOWER && type == "MowerService" && version == 2) return 3;
  if (id == BMS && type == "BmsService" && version == 1) return 2;
  return 0;
}

/// Recognize variant names supported by board configuration and autodetection.
inline bool configured_robot(std::string_view variant) {
  return variant == "YardForce" || variant == "YardForce-V4" || variant == "Universal-5S" ||
      variant == "Universal-7S" || variant == "Universal-8S" || variant == "Worx" ||
      variant == "Lyfco-E1600" || variant == "Husq310MKII" || variant == "Sabo" || variant == "xBot";
}

/// Validate a released MotorDriver ESC status byte before interpreting it as an xbot enum.
inline bool valid_esc_state(uint8_t status) {
  return status == 99 || status == 100 || status == 150 || status == 200 || status == 201;
}
}  // namespace mower_comms::released_v2
