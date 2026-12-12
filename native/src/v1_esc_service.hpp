#pragma once

#include <cstdint>

namespace openmower::v1 {
/// Private V1 service ID for controller telemetry outside the shared firmware ABI.
inline constexpr uint16_t esc_service_id = 15;
}  // namespace openmower::v1
