#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "serial.hpp"

namespace openmower::v1 {
using namespace std::chrono_literals;
// Generated Linux interfaces put steady-clock microseconds in xbot command
// packets. Remote monotonic epochs may differ, so use observed heartbeat skew.
class CommandWireClock {
 public:
  /// Select a common steady clock for local peers or estimate the remote clock offset.
  explicit CommandWireClock(bool shared_clock = false) : shared_clock_(shared_clock) {}
  /// Forget the previous lease's timing evidence while preserving the clock mode.
  void clear() { *this = CommandWireClock(shared_clock_); }

  /// Accept advancing heartbeats in microseconds and track the smallest observed clock offset.
  bool heartbeat(uint64_t stamp, Clock::time_point arrival) {
    if (stamp == 0 || stamp <= heartbeat_stamp_ || stamp > INT64_MAX / 1000) return false;
    const auto raw = std::chrono::microseconds(stamp);
    const auto offset = std::chrono::duration_cast<std::chrono::microseconds>(arrival.time_since_epoch()) - raw;
    if (shared_clock_) {
      if (offset > 250ms || offset < -20ms) return false;
      skew_ = std::chrono::microseconds::zero();
    } else if (heartbeat_stamp_ == 0 || offset < skew_) {
      skew_ = offset;
    }
    if (offset - skew_ > 250ms) return false;
    heartbeat_stamp_ = stamp;
    last_heartbeat_ = arrival;
    return true;
  }

  /// Project a command into local steady time only within the active heartbeat and age limits.
  std::optional<Clock::time_point> issued(uint64_t stamp, Clock::time_point arrival) const {
    if (!heartbeat_stamp_ || stamp < heartbeat_stamp_ || stamp > INT64_MAX / 1000 || stamp - heartbeat_stamp_ > 1'050'000ULL || arrival - last_heartbeat_ >= 1s) return {};
    const auto time = Clock::time_point(std::chrono::duration_cast<Clock::duration>(std::chrono::microseconds(stamp) + skew_));
    if (arrival - time > 250ms || time - arrival > 20ms) return {};
    return time;
  }

 private:
  bool shared_clock_{};
  uint64_t heartbeat_stamp_{};
  Clock::time_point last_heartbeat_{};
  std::chrono::microseconds skew_{};
};
}  // namespace openmower::v1
