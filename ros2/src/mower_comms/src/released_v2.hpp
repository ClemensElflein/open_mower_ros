#pragma once

#include <cstdint>
#include <string_view>

#include "service_ids.h"

namespace mower_comms::released_v2 {
// The v1.4.x and v1.5.0 schemas use the same IDs and payloads for all
// shared fields. Only adapt the four service versions audited against them.
inline uint32_t current_version(uint16_t id, std::string_view type, uint32_t version) {
  using namespace xbot::service_ids;
  if (id == META && type == "MetaService" && version == 1) return 2;
  if (id == DIFF_DRIVE && type == "DiffDriveService" && version == 1) return 2;
  if (id == MOWER && type == "MowerService" && version == 2) return 3;
  if (id == BMS && type == "BmsService" && version == 1) return 2;
  return 0;
}

inline bool supported_firmware(std::string_view version) {
  return version == "v1.4.0" || version == "v1.4.1" || version == "v1.4.2" || version == "v1.4.3" ||
      version == "v1.5.0";
}

inline bool configured_robot(std::string_view variant) {
  // Variant names used by GetRobotByName and the two board autodetections.
  return variant == "YardForce" || variant == "YardForce-V4" || variant == "Universal-5S" ||
      variant == "Universal-7S" || variant == "Universal-8S" || variant == "Worx" ||
      variant == "Lyfco-E1600" || variant == "Husq310MKII" || variant == "Sabo" || variant == "xBot";
}

inline bool valid_esc_state(uint8_t status) {
  // MotorDriver::ESCState::ESCStatus in the released firmware used these bytes
  // before xbot's generated input type changed from uint8_t to named enums.
  return status == 99 || status == 100 || status == 150 || status == 200 || status == 201;
}
}  // namespace mower_comms::released_v2
