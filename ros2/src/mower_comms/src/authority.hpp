#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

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
};

struct Target {
  double linear{};
  double angular{};
  bool blade{};
};

class Authority {
 public:
  Authority(std::filesystem::path file, bool commissioned);
  void update(Evidence evidence, Clock::time_point now);
  void invalidate();
  bool command(const std::string& session, uint64_t sequence, Target target, Clock::time_point now);
  bool acknowledge(const std::string& session, Clock::time_point now);
  bool clear_requested(Clock::time_point now) const;
  Target target(Clock::time_point now);
  std::optional<bool> storage_request() const { return storage_pending_; }
  bool persist(bool value) const;
  void storage_complete(bool value, bool ok);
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
  Clock::time_point target_time_{}, ack_time_{};
  bool commissioned_{};
  bool latched_{};
  bool storage_ok_{true};
  std::optional<bool> storage_pending_;
};
}  // namespace mower_comms
