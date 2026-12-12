#include "authority.hpp"
#include "v2_firmware.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <random>
#include <sstream>
#include <system_error>

namespace mower_comms {
namespace {
/// Maximum age of an RPM observation used to qualify blade standstill.
constexpr auto blade_sample_max_age = 1500ms;
/// Command validity measured from issue time, including transport delay.
constexpr auto permit_lifetime = 250ms;
/// V1 watchdog and scheduling margin, followed by the bound on cached RPM age.
constexpr BladeTiming native_blade_timing{1200ms, 300ms};
/// V2 maximum power hold and RPM reporting delay.
constexpr BladeTiming v2_blade_timing{13s, 1s};
/// Simulator bounds on retained blade power and RPM reporting delay.
constexpr BladeTiming simulated_blade_timing{13900ms, 100ms};
}  // namespace

std::optional<BladeTiming> blade_timing(bool v1, std::string_view firmware, std::string_view variant) {
  if (v1) return native_blade_timing;
  if (variant == "Simulation" && (firmware == v2_firmware::simulator_si || firmware == v2_firmware::simulator_raw)) {
    return simulated_blade_timing;
  }
  if (v2_firmware::released(firmware) || v2_firmware::pinned(firmware)) return v2_blade_timing;
  return {};
}

bool BladeDirectionGuard::measured_after(Clock::time_point rpm_time, Clock::time_point after, Clock::time_point now) const {
  return timing_.power_hold > Clock::duration::zero() && after != Clock::time_point{} &&
      rpm_time <= now && now - rpm_time < blade_sample_max_age && rpm_time - timing_.rpm_delay > after;
}

bool BladeDirectionGuard::stopped(double rpm, Clock::time_point rpm_time, Clock::time_point after,
                                  Clock::time_point now) const {
  // A transmitted zero-duty packet is not an applied-duty acknowledgement.
  return measured_after(rpm_time, std::max(after, last_possible_power_ + timing_.power_hold), now) &&
      std::isfinite(rpm) && std::abs(rpm) <= 5.0;
}

bool BladeDirectionGuard::allow(bool reverse, double rpm, Clock::time_point rpm_time, Clock::time_point now) const {
  return direction_ == reverse || (std::abs(rpm) < 1.0 && stopped(rpm, rpm_time, {}, now));
}

void BladeDirectionGuard::observe_output(const Target& target, Clock::time_point attempted_at) {
  if (!target.blade) return;
  // After standstill qualification, an attempted nonzero command means
  // either this direction is now active or the blade remained neutral.
  direction_ = target.reverse_blade;
  last_possible_power_ = attempted_at;
}

void BladeDirectionGuard::start_session(Clock::time_point now, BladeTiming timing) {
  // A reconnect or new host process may inherit an outstanding command.
  direction_.reset();
  last_possible_power_ = now;
  timing_ = timing;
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
  if (session != session_ || sequence <= sequence_ || issued <= rearm_after_ || issued > now ||
      now - issued >= permit_lifetime || !drive_ready()) return false;
  sequence_ = sequence;
  if (!std::isfinite(target.linear) || !std::isfinite(target.angular)) {
    target_ = {};
    target_time_ = {};
    return false;
  }
  target.blade = target.blade && evidence_.blade_healthy;
  target_ = target;
  target_time_ = now;
  target_expires_ = issued + permit_lifetime;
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
  if (!drive_ready() || target_time_ == Clock::time_point{} || now >= target_expires_) {
    target_ = {};
    target_time_ = {};
  }
  // An older observation cannot use a permit accepted after it.
  return now < target_time_ ? Target{} : target_;
}
}  // namespace mower_comms
