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
  bool operator==(const BladeTiming&) const = default;
};

std::optional<BladeTiming> blade_timing(bool v1, std::string_view firmware, std::string_view variant);

class BladeDirectionGuard {
 public:
  bool allow(bool reverse, double rpm, Clock::time_point rpm_time, Clock::time_point now) const;
  void observe_output(const Target& target, Clock::time_point attempted_at);
  void start_session(Clock::time_point now, BladeTiming timing);
  bool stopped(double rpm, Clock::time_point rpm_time, Clock::time_point after, Clock::time_point now) const;
  bool measured_after(Clock::time_point rpm_time, Clock::time_point after, Clock::time_point now) const;

 private:
  std::optional<bool> direction_;
  Clock::time_point last_possible_power_{};
  BladeTiming timing_{};
};

class TemperatureGuard {
 public:
  std::optional<bool> update(double temperature, Clock::time_point sample, Clock::time_point now,
                             double hot_threshold, double cold_threshold, Clock::duration freshness);
  bool hot() const { return hot_; }
 private:
  bool hot_{};
};

class Authority {
 public:
  Authority(std::filesystem::path file, bool commissioned);
  void update(Evidence evidence, Clock::time_point now);
  void invalidate();
  bool command(const std::string& session, uint64_t sequence, Target target, Clock::time_point issued, Clock::time_point now);
  bool acknowledge(const std::string& session, Clock::time_point now);
  bool clear_requested(Clock::time_point now) const;
  Target target(Clock::time_point now);
  std::optional<bool> storage_request() const { return storage_pending_; }
  bool persist(bool value) const;
  void storage_complete(bool value, bool ok, Clock::time_point now);
  const std::string& session() const { return session_; }
  bool latched() const { return latched_; }
  bool storage_ok() const { return storage_ok_; }
  bool drive_ready() const;
  bool commissioned() const { return commissioned_; }

 private:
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
