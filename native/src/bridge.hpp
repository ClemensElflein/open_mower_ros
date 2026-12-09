#pragma once

namespace openmower::v1 {
class Hardware;

// Registers generated xbot servers before starting the process-wide transport.
// The pinned device library owns service threads for the life of the process.
bool start_bridge(Hardware& hardware);
}  // namespace openmower::v1
