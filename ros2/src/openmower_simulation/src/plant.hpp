#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>

namespace openmower::sim {
using Clock = std::chrono::steady_clock;
struct ChassisVelocity {
  double forward{}, lateral{}, yaw_rate{};
};
struct Observation {
  Clock::time_point blade_sample_time{};
  double x{}, y{}, yaw{}, wheel_vx{}, wheel_wz{}, rpm{};
  ChassisVelocity motion;
  double battery{28.4};
  bool contact{}, charging{}, rain{}, gps{true}, live{};
  uint16_t reasons{};
  int64_t physics_stamp{};
};
struct Target {
  double vx{}, wz{};
};
struct Placement {
  double x{}, y{}, yaw{};
};

// Both backends use the same firmware watchdogs. Only one backend integrates motion.
class Plant {
 public:
  /// Start the simulated chassis at the specified dock pose.
  explicit Plant(bool external, double x, double y, double yaw)
      : Plant(external, {x, y, yaw}, {x, y, yaw}) {}
  /// Configure external or internal physics with independent dock and starting poses.
  Plant(bool external, const Placement& dock, const Placement& initial_pose)
      : external_(external), dock_(dock) {
    sample_.x = initial_pose.x;
    sample_.y = initial_pose.y;
    sample_.yaw = initial_pose.yaw;
  }
  /// Renew the watchdog and apply emergency masks while preserving an active stop latch.
  void heartbeat(uint16_t add, uint16_t clear) {
    std::lock_guard lock(mutex_);
    heartbeat_ = Clock::now();
    latched_ = (latched_ | add) & ~clear;
    if (stop_) latched_ |= latch;
  }
  /// Simulate the stop input, latching the event and clearing both demands on activation.
  void stop(bool active) {
    std::lock_guard lock(mutex_);
    stop_ = active;
    if (active) {
      latched_ |= latch;
      requested_ = {};
      blade_duty_ = 0.;
    }
  }
  /// Bound finite drive speeds in m/s and rad/s and refresh the command timestamp.
  void drive(double vx, double wz) {
    std::lock_guard lock(mutex_);
    if (!std::isfinite(vx) || !std::isfinite(wz)) return;
    requested_ = {std::clamp(vx, -1., 1.), std::clamp(wz, -2., 2.)};
    drive_time_ = Clock::now();
  }
  /// Record bounded signed blade duty and renew its watchdog.
  void blade(double duty) {
    std::lock_guard lock(mutex_);
    if (!std::isfinite(duty)) return;
    blade_duty_ = std::clamp(duty, -1.0, 1.0);
    blade_time_ = Clock::now();
  }
  /// Set whether simulated contact may charge the battery.
  void charging_allowed(bool enabled) {
    std::lock_guard lock(mutex_);
    charger_ = enabled;
  }
  /// Select the reported GNSS quality for receiver emulation.
  void gps(bool good) {
    std::lock_guard lock(mutex_);
    sample_.gps = good;
  }
  /// Set the simulated rain sensor state.
  void rain(bool wet) {
    std::lock_guard lock(mutex_);
    sample_.rain = wet;
  }
  /// Force the simulated blade's target RPM to zero while stalled.
  void stall(bool stalled) {
    std::lock_guard lock(mutex_);
    stalled_ = stalled;
  }
  /// Simulate immobilization while allowing internal wheel feedback to show slip.
  void wheels_stuck(bool stuck) {
    std::lock_guard lock(mutex_);
    stuck_ = stuck;
  }
  /// Select the low or nominal battery voltage preset.
  void low_battery(bool low) {
    std::lock_guard lock(mutex_);
    sample_.battery = low ? 22. : 28.4;
  }
  /// Set a finite simulated pack voltage from zero to 100 V.
  bool set_voltage(double volts) {
    if (!std::isfinite(volts) || volts < 0 || volts > 100.) return false;
    std::lock_guard lock(mutex_);
    sample_.battery = volts;
    return true;
  }
  /// Return the fixed dock pose used by the placement service.
  Placement dock() const { return dock_; }
  /// Report whether chassis motion is supplied by external physics.
  bool external() const { return external_; }
  /// Place the internal chassis at a pose, wrapping yaw to one revolution.
  void place(const Placement& target) {
    std::lock_guard lock(mutex_);
    sample_.x = target.x;
    sample_.y = target.y;
    sample_.yaw = std::remainder(target.yaw, 2 * std::acos(-1.));
  }
  /// Track simulation time in nanoseconds and invalidate buffered state on clock rewind.
  void observe_clock(int64_t stamp, Clock::time_point received = Clock::now()) {
    std::lock_guard lock(mutex_);
    if (!external_ || stamp < 0) return;
    if (stamp < physics_clock_.stamp) {
      // A world reset invalidates all observations from the previous clock epoch.
      physics_clock_ = pose_ = wheels_ = contact_sample_ = {};
      sample_.live = false;
      sample_.contact = false;
      sample_.charging = false;
      sample_.physics_stamp = 0;
      requested_ = {};
      blade_duty_ = 0.;
      waiting_for_clock_after_reset_ = true;
    }
    if (physics_clock_.advance(stamp, received)) waiting_for_clock_after_reset_ = false;
  }
  /// Accept a timestamped external observation of charge plate contact.
  void contact(bool touching, int64_t stamp, Clock::time_point received = Clock::now()) {
    std::lock_guard lock(mutex_);
    if (external_ && observe(contact_sample_, stamp, received)) contact_ = touching;
  }
  /// Record finite chassis pose and motion from an advancing external physics sample.
  void observe_pose(double x, double y, double yaw, int64_t stamp, Clock::time_point received = Clock::now(),
                    ChassisVelocity motion = {}) {
    std::lock_guard lock(mutex_);
    if (!external_ || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
        !std::isfinite(motion.forward) || !std::isfinite(motion.lateral) || !std::isfinite(motion.yaw_rate) ||
        !observe(pose_, stamp, received)) return;
    sample_.x = x;
    sample_.y = y;
    sample_.yaw = yaw;
    sample_.motion = motion;
    sample_.physics_stamp = stamp;
  }
  /// Record independent wheel speed and turn rate for the external backend.
  void observe_wheels(double vx, double wz, int64_t stamp, Clock::time_point received = Clock::now()) {
    std::lock_guard lock(mutex_);
    if (!external_ || !std::isfinite(vx) || !std::isfinite(wz) || !observe(wheels_, stamp, received)) return;
    sample_.wheel_vx = vx;
    sample_.wheel_wz = wz;
  }
  /// Copy a consistent plant observation under the state mutex.
  Observation snapshot() const {
    std::lock_guard lock(mutex_);
    return sample_;
  }
  /// Advance dynamics by dt seconds, apply watchdogs and return the resulting drive request.
  Target step(double dt, Clock::time_point now) {
    std::lock_guard lock(mutex_);
    using namespace std::chrono_literals;
    sample_.reasons = latched_ | (stop_ ? stop_bit : 0) | (now - heartbeat_ > 1s ? heartbeat_bit : 0);
    sample_.live = !external_ || (physics_clock_.fresh(now) && pose_.matches(physics_clock_, now) &&
                                  wheels_.matches(physics_clock_, now));
    if (sample_.reasons || !sample_.live) {
      requested_ = {};
      blade_duty_ = 0.;
    }
    Target target = now - drive_time_ > 500ms ? Target{} : requested_;
    double rpm_target = !stalled_ && now - blade_time_ < 10s ? 5000. * blade_duty_ : 0.;
    // Pass through measured rest before accelerating the rotor in the opposite direction.
    if (sample_.rpm * rpm_target < 0) rpm_target = 0.;
    const double limit = (std::abs(rpm_target) < std::abs(sample_.rpm) ? 6500. : 3500.) * dt;
    sample_.rpm += std::clamp(rpm_target - sample_.rpm, -limit, limit);
    sample_.blade_sample_time = now;
    if (!external_) {
      sample_.wheel_vx += std::clamp(target.vx - sample_.wheel_vx, -1.5 * dt, 1.5 * dt);
      sample_.wheel_wz += std::clamp(target.wz - sample_.wheel_wz, -4. * dt, 4. * dt);
      sample_.motion = stuck_ ? ChassisVelocity{} : ChassisVelocity{sample_.wheel_vx, 0., sample_.wheel_wz};
      if (!stuck_) {
        sample_.x += sample_.wheel_vx * dt * std::cos(sample_.yaw + sample_.wheel_wz * dt / 2);
        sample_.y += sample_.wheel_vx * dt * std::sin(sample_.yaw + sample_.wheel_wz * dt / 2);
        sample_.yaw = std::remainder(sample_.yaw + sample_.wheel_wz * dt, 2 * std::acos(-1.));
      }
      sample_.contact = std::hypot(sample_.x - dock_.x, sample_.y - dock_.y) < 0.09 &&
                        std::abs(std::remainder(sample_.yaw - dock_.yaw, 2 * std::acos(-1.))) < 0.22;
    } else
      sample_.contact = sample_.live && contact_ && contact_sample_.matches(physics_clock_, now);
    sample_.charging = charger_ && sample_.contact;
    if (sample_.charging && sample_.battery < 29.26)
      sample_.battery = std::min(29.26, sample_.battery + 0.0008 * dt);
    if (!sample_.charging)
      sample_.battery = std::max(0., sample_.battery - 0.0001 * dt);
    return stuck_ && external_ ? Target{} : target;
  }

 private:
  struct PhysicsSample {
    int64_t stamp{};
    Clock::time_point received{};

    /// Accept only increasing nanosecond stamps and remember their steady arrival time.
    bool advance(int64_t value, Clock::time_point arrival) {
      if (value <= stamp) return false;
      stamp = value;
      received = arrival;
      return true;
    }
    /// Require a positive timestamp received within half a second.
    bool fresh(Clock::time_point now) const {
      return stamp > 0 && now - received < std::chrono::milliseconds(500);
    }
    /// Test whether two physics timestamps differ by less than half a second.
    bool near(int64_t other) const { return std::abs(stamp - other) < 500'000'000; }
    /// Require a recently received sample close to the simulator clock.
    bool matches(const PhysicsSample& clock, Clock::time_point now) const {
      return fresh(now) && clock.near(stamp);
    }
  };
  /// Accept an advancing observation compatible with the current simulation clock epoch.
  bool observe(PhysicsSample& sample, int64_t stamp, Clock::time_point received) const {
    // Reject delayed samples from before a reset without poisoning the new sequence.
    return !waiting_for_clock_after_reset_ && stamp > 0 &&
           (!physics_clock_.fresh(received) || physics_clock_.near(stamp)) &&
           sample.advance(stamp, received);
  }

  /// Latch, physical stop and heartbeat timeout masks from services/emergency_service.json.
  static constexpr uint16_t latch = 1u, stop_bit = 1u << 2, heartbeat_bit = 1u << 6;
  mutable std::mutex mutex_;
  bool external_, stop_{}, charger_{true}, stalled_{}, stuck_{}, contact_{};
  double blade_duty_{};
  bool waiting_for_clock_after_reset_{};
  const Placement dock_;
  uint16_t latched_{};
  Observation sample_{};
  Target requested_{};
  Clock::time_point heartbeat_{}, drive_time_{}, blade_time_{};
  PhysicsSample physics_clock_, pose_, wheels_, contact_sample_;
};
}  // namespace openmower::sim
