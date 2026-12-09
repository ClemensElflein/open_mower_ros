#include "authority.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cmath>
#include <fstream>
#include <random>
#include <sstream>
#include <system_error>

namespace mower_comms {
namespace {
// The V2 firmware sends the last ESC reading every 500 ms and can retain it for
// one second. Allow for the host's 250 ms peer projection bound, plus 250 ms
// for command delivery and scheduling before treating a report as post-neutral.
constexpr auto neutral_evidence_delay = 1500ms;
constexpr auto command_continuity = 250ms;
constexpr auto blade_sample_max_age = 1500ms;
}  // namespace

bool BladeDirectionGuard::allow(bool reverse, double rpm, Clock::time_point rpm_time, Clock::time_point now) const {
  if (direction_ == reverse) return true;
  return neutral_since_ != Clock::time_point{} && now >= last_neutral_ && now - last_neutral_ < command_continuity &&
      rpm_time > neutral_since_ + neutral_evidence_delay && rpm_time > before_neutral_rpm_ &&
      rpm_time <= now && now - rpm_time < blade_sample_max_age && std::isfinite(rpm) && std::abs(rpm) < 1.0;
}

void BladeDirectionGuard::observe_output(const Target& target, bool sent, Clock::time_point rpm_time, Clock::time_point sent_at) {
  if (target.blade && sent) direction_ = target.reverse_blade;
  if (target.blade || !sent) {
    neutral_since_ = last_neutral_ = {};
    return;
  }
  if (neutral_since_ == Clock::time_point{} || sent_at - last_neutral_ >= command_continuity) {
    neutral_since_ = sent_at;
    before_neutral_rpm_ = rpm_time;
  }
  last_neutral_ = sent_at;
}

void BladeDirectionGuard::reset() {
  direction_.reset();
  neutral_since_ = last_neutral_ = before_neutral_rpm_ = {};
}

std::optional<bool> TemperatureGuard::update(double temperature, Clock::time_point sample, Clock::time_point now,
                                             double hot_threshold, double cold_threshold, Clock::duration freshness) {
  if (!(hot_threshold > cold_threshold) || !std::isfinite(temperature) || sample == Clock::time_point{} ||
      sample > now || now - sample >= freshness) return std::nullopt;
  if (temperature >= hot_threshold) hot_ = true;
  else if (temperature <= cold_threshold) hot_ = false;
  return hot_;
}

Authority::Authority(std::filesystem::path file, bool commissioned)
    : latch_file_(std::move(file)), commissioned_(commissioned) {
  std::random_device random;
  std::ostringstream token;
  token << std::hex << random() << random() << random() << random();
  process_id_ = token.str();
  reset_session();
  std::error_code error;
  auto dir = latch_file_.parent_path();
  if (dir.empty()) dir = ".";
  std::filesystem::create_directories(dir, error);
  if (!error) latched_ = std::filesystem::exists(latch_file_, error);
  if (error || (commissioned_ && ::access(dir.c_str(), W_OK) != 0)) {
    latched_ = true;
    storage_ok_ = false;
  }
}

bool Authority::persist(bool value) const {
  std::error_code error;
  if (value) {
    int file = ::open(latch_file_.c_str(), O_WRONLY | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (file < 0) return false;
    const bool saved = ::fsync(file) == 0;
    ::close(file);
    if (!saved) return false;
  } else {
    std::filesystem::remove(latch_file_, error);
    if (error) return false;
  }
  auto dir = latch_file_.parent_path();
  if (dir.empty()) dir = ".";
  const int file = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (file < 0) return false;
  const bool saved = ::fsync(file) == 0;
  ::close(file);
  return saved;
}

void Authority::reset_session() {
  session_ = process_id_ + "-" + std::to_string(++epoch_);
  sequence_ = 0;
  target_ = {};
  target_time_ = {};
  ack_time_ = {};
}

void Authority::invalidate() {
  if (storage_pending_ == false) storage_pending_ = true;
  evidence_ = {};
  reset_session();
}

void Authority::update(Evidence evidence, Clock::time_point now) {
  const bool was_ready = drive_ready();
  const bool changed_link = evidence_.link_online != evidence.link_online;
  evidence_ = evidence;
  const bool active_cause = evidence_.emergency_known && evidence_.emergency_active;
  const bool trip = active_cause || (evidence_.emergency_known && evidence_.firmware_latched);
  const bool new_trip = trip && !latched_;
  if (changed_link || (was_ready && !drive_ready()) || new_trip) reset_session();
  if (!evidence_.emergency_known || active_cause || !evidence_.link_online) {
    ack_time_ = {};
    if (storage_pending_ == false) storage_pending_ = true;
  }
  if (new_trip) {
    latched_ = true;
    storage_pending_ = true;
  } else if (trip && storage_pending_ == false) {
    storage_pending_ = true;
  }
  if (clear_requested(now) && evidence_.emergency_sample > ack_time_ &&
      !evidence_.firmware_latched && !storage_pending_) {
    storage_pending_ = false;
    ack_time_ = {};
  }
  if (!drive_ready()) {
    target_ = {};
    target_time_ = {};
  } else if (!evidence_.blade_healthy) {
    target_.blade = false;
  }
}

bool Authority::drive_ready() const {
  return commissioned_ && storage_ok_ && !latched_ && evidence_.link_online && evidence_.emergency_known &&
      !evidence_.emergency_active && !evidence_.firmware_latched && evidence_.drive_healthy;
}

bool Authority::command(const std::string& session, uint64_t sequence, Target target, Clock::time_point issued, Clock::time_point now) {
  if (session != session_ || sequence <= sequence_ || issued <= rearm_after_ || !drive_ready()) return false;
  sequence_ = sequence;
  if (!std::isfinite(target.linear) || !std::isfinite(target.angular)) {
    target_ = {};
    target_time_ = {};
    return false;
  }
  target.blade = target.blade && evidence_.blade_healthy;
  target_ = target;
  target_time_ = now;
  return true;
}

bool Authority::acknowledge(const std::string& session, Clock::time_point now) {
  if (session != session_ || !evidence_.link_online || !evidence_.emergency_known ||
      evidence_.emergency_active || !latched_ || storage_pending_ || clear_requested(now)) return false;
  target_ = {};
  target_time_ = {};
  ack_time_ = now;
  return true;
}

bool Authority::clear_requested(Clock::time_point now) const {
  return ack_time_ != Clock::time_point{} && now - ack_time_ < 3s && now >= ack_time_;
}

void Authority::storage_complete(bool value, bool ok, Clock::time_point now) {
  if (storage_pending_ != value) return;
  storage_pending_.reset();
  storage_ok_ = ok;
  if (!value && ok) {
    latched_ = false;
    rearm_after_ = now;
  }
}

Target Authority::target(Clock::time_point now) {
  if (!drive_ready() || target_time_ == Clock::time_point{} || now < target_time_ || now - target_time_ >= 250ms) {
    target_ = {};
    target_time_ = {};
  }
  return target_;
}
}  // namespace mower_comms
