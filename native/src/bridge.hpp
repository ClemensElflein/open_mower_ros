#pragma once

namespace openmower::v1 {
class Hardware;

/// Start the xbot services and transport, returning false on startup failure.
/// The hardware must outlive the process-wide service threads.
bool start_bridge(Hardware& hardware);
}  // namespace openmower::v1
