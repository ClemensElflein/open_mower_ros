#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>

namespace openmower::sim {
using Clock = std::chrono::steady_clock;
struct Observation {
  double x{}, y{}, yaw{}, vx{}, wz{}, rpm{};
  double battery{28.4};
  bool contact{}, charging{}, rain{}, gps{true}, live{};
  uint16_t reasons{};
};
struct Target {
  double vx{}, wz{};
};

// Both backends use the same firmware watchdogs. Only one backend integrates motion.
class Plant {
 public:
  explicit Plant(bool external, double x, double y, double yaw)
      : external_(external), dock_x_(x), dock_y_(y), dock_yaw_(yaw) {
    sample_.x = x;
    sample_.y = y;
    sample_.yaw = yaw;
  }
  void heartbeat(uint16_t add, uint16_t clear) {
    std::lock_guard lock(mutex_);
    heartbeat_ = Clock::now();
    latched_ = (latched_ | add) & ~clear;
    if (stop_) latched_ |= latch;
  }
  void stop(bool active) {
    std::lock_guard lock(mutex_);
    stop_ = active;
    if (active) {
      latched_ |= latch;
      requested_ = {};
      blade_ = false;
    }
  }
  void drive(double vx, double wz) {
    std::lock_guard lock(mutex_);
    if (!std::isfinite(vx) || !std::isfinite(wz)) return;
    requested_ = {std::clamp(vx, -1., 1.), std::clamp(wz, -2., 2.)};
    drive_time_ = Clock::now();
  }
  void blade(bool enabled) {
    std::lock_guard lock(mutex_);
    blade_ = enabled;
    blade_time_ = Clock::now();
  }
  void charging_allowed(bool enabled) {
    std::lock_guard lock(mutex_);
    charger_ = enabled;
  }
  void gps(bool good) {
    std::lock_guard lock(mutex_);
    sample_.gps = good;
  }
  void rain(bool wet) {
    std::lock_guard lock(mutex_);
    sample_.rain = wet;
  }
  void stall(bool stalled) {
    std::lock_guard lock(mutex_);
    stalled_ = stalled;
  }
  void wheels_stuck(bool stuck) {
    std::lock_guard lock(mutex_);
    stuck_ = stuck;
  }
  void low_battery(bool low) {
    std::lock_guard lock(mutex_);
    sample_.battery = low ? 22. : 28.4;
  }
  void contact(bool touching) {
    std::lock_guard lock(mutex_);
    contact_ = touching;
    contact_time_ = Clock::now();
  }
  void observe_pose(double x, double y, double yaw) {
    std::lock_guard lock(mutex_);
    if (!external_) return;
    sample_.x = x;
    sample_.y = y;
    sample_.yaw = yaw;
    feedback_time_ = Clock::now();
  }
  void observe_wheels(double vx, double wz) {
    std::lock_guard lock(mutex_);
    sample_.vx = vx;
    sample_.wz = wz;
    wheel_time_ = Clock::now();
  }
  Observation snapshot() const {
    std::lock_guard lock(mutex_);
    return sample_;
  }
  Target step(double dt, Clock::time_point now) {
    std::lock_guard lock(mutex_);
    using namespace std::chrono_literals;
    sample_.reasons = latched_ | (stop_ ? stop_bit : 0) | (now - heartbeat_ > 1s ? heartbeat_bit : 0);
    sample_.live = !external_ || (now - feedback_time_ < 500ms && now - wheel_time_ < 500ms);
    if (sample_.reasons || !sample_.live) {
      requested_ = {};
      blade_ = false;
    }
    Target target = now - drive_time_ > 500ms ? Target{} : requested_;
    const double rpm_target = blade_ && !stalled_ && now - blade_time_ < 10s ? 3300. : 0.;
    sample_.rpm += std::clamp(rpm_target - sample_.rpm, -6500. * dt, 3500. * dt);
    if (!external_) {
      sample_.vx += std::clamp(target.vx - sample_.vx, -1.5 * dt, 1.5 * dt);
      sample_.wz += std::clamp(target.wz - sample_.wz, -4. * dt, 4. * dt);
      if (!stuck_) {
        sample_.x += sample_.vx * dt * std::cos(sample_.yaw + sample_.wz * dt / 2);
        sample_.y += sample_.vx * dt * std::sin(sample_.yaw + sample_.wz * dt / 2);
        sample_.yaw = std::remainder(sample_.yaw + sample_.wz * dt, 2 * std::acos(-1.));
      }
      sample_.contact = std::hypot(sample_.x - dock_x_, sample_.y - dock_y_) < 0.09 &&
                        std::abs(std::remainder(sample_.yaw - dock_yaw_, 2 * std::acos(-1.))) < 0.22;
    } else
      sample_.contact = contact_ && now - contact_time_ < 500ms;
    sample_.charging = charger_ && sample_.contact;
    sample_.battery = std::clamp(sample_.battery + (sample_.charging ? 0.0008 : -0.0001) * dt, 20., 29.26);
    return target;
  }

 private:
  // Wire bit positions are defined by services/emergency_service.json.
  static constexpr uint16_t latch = 1u, stop_bit = 1u << 2, heartbeat_bit = 1u << 6;
  mutable std::mutex mutex_;
  bool external_, stop_{}, charger_{true}, blade_{}, stalled_{}, stuck_{}, contact_{};
  double dock_x_, dock_y_, dock_yaw_;
  uint16_t latched_{};
  Observation sample_{};
  Target requested_{};
  Clock::time_point heartbeat_{}, drive_time_{}, blade_time_{}, feedback_time_{}, wheel_time_{}, contact_time_{};
};
}  // namespace openmower::sim
