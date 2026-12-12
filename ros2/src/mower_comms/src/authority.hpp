#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace mower_comms {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Evidence {
  bool link_online{};
  bool emergency_known{};
  bool emergency_active{};
  bool firmware_latched{};
  bool drive_healthy{};
  bool blade_healthy{};
  Clock::time_point emergency_sample{};
};

struct EmergencyObservation {
  bool known{};
  bool active{};
};

/// Classify a fresh reason mask, treating unrecognized bits as active emergency causes.
inline EmergencyObservation observe_emergency(uint16_t bits, uint16_t causes, uint16_t unclear, uint16_t latch, bool fresh) {
  const uint16_t unknown = static_cast<uint16_t>(bits & ~(causes | unclear | latch));
  const bool active = fresh && ((bits & causes) != 0 || unknown != 0);
  return {fresh && ((bits & unclear) == 0 || active), active};
}

struct Target {
  double linear{};
  double angular{};
  bool blade{};
  bool reverse_blade{};
  uint64_t blade_request_id{};
};

struct BladeTiming {
  Clock::duration power_hold;
  Clock::duration rpm_delay;
  /// Compare both the power hold and RPM delay bounds.
  bool operator==(const BladeTiming&) const = default;
};

/// Select timing bounds for a recognized bridge or firmware and variant combination.
std::optional<BladeTiming> blade_timing(bool v1, std::string_view firmware, std::string_view variant);

class BladeDirectionGuard {
 public:
  /// Permit the current direction or require proven standstill below 1 RPM before changing it.
  bool allow(bool reverse, double rpm, Clock::time_point rpm_time, Clock::time_point now) const;
  /// Record the direction and time of an attempted powered command even if delivery is uncertain.
  void observe_output(const Target& target, Clock::time_point attempted_at);
  /// Assume power may persist from a previous connection and require fresh standstill evidence.
  void start_session(Clock::time_point now, BladeTiming timing);
  /// Require at most 5 RPM measured beyond both the requested cutoff and possible retained power.
  bool stopped(double rpm, Clock::time_point rpm_time, Clock::time_point after, Clock::time_point now) const;
  /// Check that a fresh reading postdates the cutoff even after allowing for cached RPM.
  bool measured_after(Clock::time_point rpm_time, Clock::time_point after, Clock::time_point now) const;

 private:
  std::optional<bool> direction_;
  Clock::time_point last_possible_power_{};
  BladeTiming timing_{};
};

class TemperatureGuard {
 public:
  /// Apply hot and cold thresholds with hysteresis. Invalid or stale input returns no decision.
  std::optional<bool> update(double temperature, Clock::time_point sample, Clock::time_point now,
                             double hot_threshold, double cold_threshold, Clock::duration freshness);
  /// Read the last established thermal state.
  bool hot() const { return hot_; }
 private:
  bool hot_{};
};

class Authority {
 public:
  /// Restore the persistent emergency latch and block actuation if its storage is unavailable.
  Authority(std::filesystem::path file, bool commissioned);
  /// Reconcile current hardware evidence with the session, latch and outstanding targets.
  void update(Evidence evidence, Clock::time_point now);
  /// Revoke the session and cancel any pending latch removal.
  void invalidate();
  /// Accept fresh, increasing commands for the ready session and gate blade demand on blade health.
  bool command(const std::string& session, uint64_t sequence, Target target, Clock::time_point issued, Clock::time_point now);
  /// Begin a timed latch release for the current session when active causes have cleared.
  bool acknowledge(const std::string& session, Clock::time_point now);
  /// Check whether the operator's release request is still valid.
  bool clear_requested(Clock::time_point now) const;
  /// Return the permitted target or zero output, discarding expired or disallowed demand.
  Target target(Clock::time_point now);
  /// Return the pending latch file operation, or no value when storage is idle.
  std::optional<bool> storage_request() const { return storage_pending_; }
  /// Create or remove the latch file and sync its parent directory before reporting success.
  bool persist(bool value) const;
  /// Apply the matching write result and require new commands after a successful release.
  void storage_complete(bool value, bool ok, Clock::time_point now);
  /// Borrow the current command session identifier until the next reset.
  const std::string& session() const { return session_; }
  /// Check whether the host emergency latch is engaged.
  bool latched() const { return latched_; }
  /// Report whether latch initialization or the latest storage operation succeeded.
  bool storage_ok() const { return storage_ok_; }
  /// Check commissioning, latch storage, emergency state, link and drive health together.
  bool drive_ready() const;
  /// Report whether this installation is configured for actuation.
  bool commissioned() const { return commissioned_; }

 private:
  /// Rotate the session identifier and discard sequence, command and acknowledgement state.
  void reset_session();
  std::filesystem::path latch_file_;
  std::string process_id_, session_;
  uint64_t epoch_{}, sequence_{};
  Evidence evidence_{};
  Target target_{};
  Clock::time_point target_time_{}, target_expires_{}, ack_time_{}, rearm_after_{};
  bool commissioned_{};
  bool latched_{};
  bool storage_ok_{true};
  std::optional<bool> storage_pending_;
};
}  // namespace mower_comms
