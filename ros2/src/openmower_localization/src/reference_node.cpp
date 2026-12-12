#include <GeographicLib/UTMUPS.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <iterator>
#include <limits>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <openmower_interfaces/msg/gnss_course.hpp>
#include <openmower_interfaces/msg/gnss_heading.hpp>
#include <openmower_interfaces/msg/hardware_status.hpp>
#include <openmower_interfaces/msg/localization_status.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <string>
#include <tf2_ros/transform_broadcaster.hpp>
#include <utility>
#include <vector>

#include "xbot_positioning_core.h"

namespace {
using geometry_msgs::msg::PoseWithCovarianceStamped;
using Heading = openmower_interfaces::msg::GnssHeading;
using geometry_msgs::msg::TransformStamped;
using geometry_msgs::msg::TwistStamped;
using geometry_msgs::msg::TwistWithCovarianceStamped;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::NavSatFix;
using Course = openmower_interfaces::msg::GnssCourse;
using Status = openmower_interfaces::msg::LocalizationStatus;
using Steady = std::chrono::steady_clock;
/// Half a revolution in radians for heading wrap and reverse travel.
constexpr double pi = 3.14159265358979323846;
/// Maximum motion sampling gap in seconds for GNSS course alignment.
constexpr double course_motion_window = 0.15;
/// Minimum absolute forward speed in metres per second for course-derived heading.
constexpr double course_min_speed = 0.1;
/// Maximum turn rate in radians per second for near-straight course observations.
constexpr double course_max_yaw_rate = 0.15;
/// Upper bound on the wheel and gyro alignment window.
constexpr double heading_motion_window = 0.15;       // seconds
/// Averaging time for comparing encoder and gyro turn rates.
constexpr double heading_rate_filter_time = 0.12;    // seconds
/// Limit on accumulated heading error and disagreement with the filter.
constexpr double max_heading_uncertainty = 0.30;    // radians
/// Turn rate discrepancy tolerated without corroborating rotation.
constexpr double max_unmatched_yaw_rate = 0.12;      // radians per second
/// Additional discrepancy allowed when both sensors observe the same turn.
constexpr double wheel_slip_allowance = 0.85;        // fraction of shared turn rate
/// Constant contribution to integrated gyro uncertainty.
constexpr double gyro_residual_bias = 0.003;         // radians per second
/// Rate-dependent contribution to integrated gyro uncertainty.
constexpr double gyro_scale_uncertainty = 0.01;      // fraction of measured angular velocity

struct Sample {
  double stamp = -1;
  Steady::time_point received{};
};

struct MotionSample {
  Sample observation;
  double value;
};
using MotionHistory = std::deque<MotionSample>;

struct TrackedHeading {
  Sample through;
  double yaw;
  double uncertainty;
  double average_gyro = 0;
  double average_wheel = 0;
};

/// Convert a ROS stamp to fractional seconds for observation matching.
double seconds(const builtin_interfaces::msg::Time& time) {
  return rclcpp::Time(time).seconds();
}

/// Encode a planar yaw in radians as a unit quaternion.
geometry_msgs::msg::Quaternion quaternion(double yaw) {
  geometry_msgs::msg::Quaternion result;
  result.z = std::sin(yaw / 2);
  result.w = std::cos(yaw / 2);
  return result;
}

/// Build a stamped planar transform from the header frame to the requested child.
TransformStamped transform(const std_msgs::msg::Header& header, const std::string& child, double x, double y,
                           double yaw) {
  TransformStamped t;
  t.header = header;
  t.child_frame_id = child;
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.rotation = quaternion(yaw);
  return t;
}

class ReferenceNode : public rclcpp::Node {
 public:
  /// Configure the reference estimator, sensor subscriptions and optional comparison outputs.
  ReferenceNode() : Node("localization"), tf_(*this) {
    max_age_ = declare_parameter("sensor_timeout", 1.0);
    max_sigma_ = declare_parameter("max_gps_accuracy", 0.2);
    max_speed_ = declare_parameter("max_physical_speed", 2.0);
    heading_age_ = declare_parameter("heading_timeout", 10.0);
    min_baseline_ = declare_parameter("heading_baseline", 0.5);
    offset_x_ = declare_parameter("antenna_offset_x", 0.0);
    offset_y_ = declare_parameter("antenna_offset_y", 0.0);
    gyro_bias_ = declare_parameter("gyro_offset", 0.0);
    local_input_ = declare_parameter("local_cartesian", false);
    bool has_datum = declare_parameter("datum_set", false);
    const double lat = declare_parameter("datum_lat", 0.0);
    const double lon = declare_parameter("datum_long", 0.0);
    for (double value : {max_age_, max_sigma_, max_speed_, heading_age_, min_baseline_}) {
      if (!std::isfinite(value) || value <= 0) throw std::invalid_argument("Invalid localization threshold");
    }
    if (has_datum) GeographicLib::UTMUPS::Forward(lat, lon, zone_, north_, east_, northing_);
    filter_.setAntennaOffset(offset_x_, offset_y_);
    const auto sensors = rclcpp::SensorDataQoS();
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    if (declare_parameter("comparison_inputs", false)) {
      trial_fix_ = create_publisher<PoseWithCovarianceStamped>("localization/comparison/gnss_position", sensors);
      trial_heading_ = create_publisher<PoseWithCovarianceStamped>("localization/comparison/gnss_heading", sensors);
      accepted_heading_ =
          create_publisher<PoseWithCovarianceStamped>("localization/comparison/accepted_gnss_heading", sensors);
    }
    permit_sub_ = create_subscription<std_msgs::msg::Bool>(
        "localization/use_gnss", latched, [this](const std_msgs::msg::Bool& msg) { set_gnss(msg.data); });
    hardware_sub_ = create_subscription<openmower_interfaces::msg::HardwareStatus>(
        "hardware/status", sensors, [this](const openmower_interfaces::msg::HardwareStatus& msg) {
          if (!accept(hardware_, msg.header.stamp)) return;
          contact_ = msg.online && msg.charging && msg.dock_contact;
          if (!contact_) dock_aligned_ = false;
        });
    dock_sub_ = create_subscription<PoseWithCovarianceStamped>(
        "localization/dock_reference", latched, [this](const PoseWithCovarianceStamped& msg) {
          if (!contact_ || !fresh(hardware_, max_age_) || msg.header.frame_id != "map" ||
              !accept(dock_ref_, msg.header.stamp))
            return;
          const auto& p = msg.pose.pose.position;
          const auto& q = msg.pose.pose.orientation;
          const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(norm) || std::abs(norm - 1) > 0.001) return;
          const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
          if (!wheel_yaw_available(dock_ref_.stamp) || !fresh(imu_, heading_window()) ||
              std::abs(speed_) > 0.03 || std::abs(omega_) > 0.08 ||
              std::abs(heading_wheels_.back().value) > 0.08) return;
          filter_.setState(p.x, p.y, yaw, 0, 0);
          seeded_ = dock_aligned_ = true;
          heading_seeded_ = true;
          tracked_heading_.reset();
          anchor_heading(yaw, msg.pose.covariance[35], dock_ref_);
          travel_since_fix_ = 0;
          recovery_.reset();
          last_x_ = p.x + std::cos(yaw) * offset_x_ - std::sin(yaw) * offset_y_;
          last_y_ = p.y + std::sin(yaw) * offset_x_ + std::cos(yaw) * offset_y_;
        });
    wheel_sub_ = create_subscription<TwistStamped>("hardware/twist", sensors, [this](const TwistStamped& msg) {
      const auto speed = msg.twist.linear.x;
      const auto angular = msg.twist.angular.z;
      const auto previous = wheel_;
      if (std::isfinite(speed) && std::abs(speed) <= max_speed_ && accept(wheel_, msg.header.stamp)) {
        const bool changed_direction = (speed > 0) != (speed_ > 0);
        if (changed_direction || std::abs(speed) < 0.03) baseline_.reset();
        const double window = std::min(max_age_, course_motion_window);
        if (changed_direction || std::abs(speed) < course_min_speed || std::abs(speed_) < course_min_speed ||
            wheel_.stamp - previous.stamp > window ||
            std::chrono::duration<double>(wheel_.received - previous.received).count() > window) {
          course_motion_since_ = wheel_.stamp;
          course_wheels_.clear();
        }
        speed_ = speed;
        if (!std::isfinite(angular) || std::abs(angular) > 12.0) {
          // A board with unknown wheel yaw units can still report measured forward speed.
          heading_wheels_.clear();
          lose_tracked_heading("HEADING_MOTION_UNAVAILABLE");
          baseline_.reset();
          dock_aligned_ = false;
        } else {
          if (!continuous(previous, wheel_, heading_window())) {
            heading_wheels_.clear();
            baseline_.reset();
          }
          if (std::abs(angular) > course_max_yaw_rate) baseline_.reset();
          record_motion(heading_wheels_, wheel_, angular);
          update_tracked_heading();
        }
        if (std::abs(speed_) >= course_min_speed) record_motion(course_wheels_, wheel_, speed_);
        update_course();
      }
    });
    imu_sub_ = create_subscription<Imu>("hardware/imu", sensors, [this](const Imu& msg) { imu(msg); });
    fix_sub_ = create_subscription<NavSatFix>("hardware/fix", sensors, [this](const NavSatFix& msg) {
      if (local_input_ || !gps_enabled_) return;
      if (zone_ < 0 || msg.status.status != sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX ||
          msg.position_covariance_type == NavSatFix::COVARIANCE_TYPE_UNKNOWN || !std::isfinite(msg.latitude) ||
          !std::isfinite(msg.longitude) || std::abs(msg.latitude) > 90 || std::abs(msg.longitude) > 180) {
        invalidate_fix(msg.header.stamp);
        return;
      }
      int z;
      bool north;
      double x, y, convergence, scale;
      try {
        GeographicLib::UTMUPS::Forward(msg.latitude, msg.longitude, z, north, x, y, convergence, scale, zone_);
      } catch (const GeographicLib::GeographicErr&) {
        invalidate_fix(msg.header.stamp);
        return;
      }
      if (north != north_) {
        invalidate_fix(msg.header.stamp);
        return;
      }
      if (position(msg.header.stamp, x - east_, y - northing_, msg.position_covariance[0], msg.position_covariance[4])) {
        course_fix_frame_ = msg.header.frame_id;
        course_grid_convergence_ = convergence * pi / 180.0;
        update_course();
        update_vehicle_heading();
      }
    });
    vehicle_heading_sub_ = create_subscription<Heading>("hardware/gnss_heading", sensors, [this](const Heading& msg) {
      if (!local_input_ && gps_enabled_ && msg.header.frame_id == "map" &&
          std::isfinite(msg.yaw_rad) && std::isfinite(msg.variance_rad2) &&
          msg.variance_rad2 > 0 && msg.variance_rad2 < 0.04 && accept(vehicle_heading_stamp_, msg.header.stamp)) {
        vehicle_heading_ = msg;
        update_vehicle_heading();
      }
    });
    course_sub_ = create_subscription<Course>("hardware/gnss_course", sensors, [this](const Course& msg) {
      if (!local_input_ && gps_enabled_ && accept(course_stamp_, msg.header.stamp)) {
        course_ = msg;
        update_course();
      }
    });
    local_sub_ = create_subscription<PoseWithCovarianceStamped>(
        "hardware/gnss_local", sensors, [this](const PoseWithCovarianceStamped& msg) {
          if (!local_input_ || !gps_enabled_ || msg.header.frame_id != "map") return;
          const auto& p = msg.pose.pose.position;
          if (!position(msg.header.stamp, p.x, p.y, msg.pose.covariance[0], msg.pose.covariance[7])) return;
          const auto& q = msg.pose.pose.orientation;
          const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
          const double var = msg.pose.covariance[35];
          if (var > 0 && var < 0.04 && std::abs(norm - 1) < 0.001) {
            heading(std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), var, fix_, true);
          }
        });
    velocity_sub_ = create_subscription<TwistWithCovarianceStamped>(
        "hardware/gnss_velocity", sensors, [this](const TwistWithCovarianceStamped& msg) {
          if (!gps_enabled_ || msg.header.frame_id != "map" || !fresh(fix_, max_age_) || !fresh(wheel_, max_age_))
            return;
          if (seconds(msg.header.stamp) != fix_.stamp) return;
          const auto& v = msg.twist.twist.linear;
          const double var = std::max(msg.twist.covariance[0], msg.twist.covariance[7]);
          if (var <= 0 || !std::isfinite(var) || !std::isfinite(v.x) || !std::isfinite(v.y) ||
              std::hypot(v.x, v.y) < std::max(0.1, 4 * std::sqrt(var)) || std::abs(speed_) < 0.1 ||
              std::abs(omega_) > 0.25 || !accept(velocity_, msg.header.stamp))
            return;
          heading(std::atan2(v.y, v.x) + (speed_ < 0 ? pi : 0), var / (v.x * v.x + v.y * v.y), velocity_);
        });
    pose_pub_ = create_publisher<PoseWithCovarianceStamped>("localization/pose", 5);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 5);
    status_pub_ = create_publisher<Status>("localization/status", 5);
    gate_ = create_service<std_srvs::srv::SetBool>(
        "localization/enable_gnss",
        [this](const std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {
          set_gnss(req->data);
          res->success = true;
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { publish_status(); });
  }

 private:
  /// Gate GNSS input and clear pending position and heading evidence on a mode change.
  void set_gnss(bool enable) {
    if (gps_enabled_ != enable) {
      fix_good_ = false;
      baseline_.reset();
      recovery_.reset();
      course_.reset();
      vehicle_heading_.reset();
    }
    gps_enabled_ = enable;
  }
  /// Bound both ROS sample age and elapsed steady time since receipt.
  bool fresh(const Sample& sample, double timeout) const {
    const double age = now().seconds() - sample.stamp;
    return sample.stamp >= 0 && age >= -0.02 && age <= timeout &&
           std::chrono::duration<double>(Steady::now() - sample.received).count() <= timeout;
  }
  /// Replace the last sample only with a fresh, advancing timestamp.
  bool accept(Sample& sample, const builtin_interfaces::msg::Time& stamp) {
    Sample candidate{seconds(stamp), Steady::now()};
    if (candidate.stamp <= sample.stamp || !fresh(candidate, max_age_)) return false;
    sample = candidate;
    return true;
  }
  /// Drop position confidence and recovery history on a new invalid fix.
  void invalidate_fix(const builtin_interfaces::msg::Time& stamp) {
    if (accept(last_fix_input_, stamp)) {
      fix_good_ = false;
      baseline_.reset();
      recovery_.reset();
    }
  }
  /// Fuse vehicle heading only with an accepted position from the same receiver epoch.
  void update_vehicle_heading() {
    if (!vehicle_heading_) return;
    if (!fresh(vehicle_heading_stamp_, max_age_) || vehicle_heading_stamp_.stamp < last_fix_input_.stamp) {
      vehicle_heading_.reset();
      return;
    }
    if (!fix_good_ || !fresh(fix_, max_age_) || fix_.stamp != vehicle_heading_stamp_.stamp) return;
    heading(vehicle_heading_->yaw_rad, vehicle_heading_->variance_rad2, vehicle_heading_stamp_, true);
    vehicle_heading_.reset();
  }
  /// Validate and unwrap yaw, then seed or correct the filter and update heading evidence.
  void heading(double yaw, double variance, const Sample& sample, bool absolute = false) {
    if (!std::isfinite(yaw) || !std::isfinite(variance) || variance <= 0 || variance > 0.09) return;
    PoseWithCovarianceStamped measured;
    if (trial_heading_) {
      last_measured_yaw_ = yaw;
      last_measured_yaw_stamp_ = sample.stamp;
      measured.header.frame_id = "map";
      measured.header.stamp = rclcpp::Time(static_cast<int64_t>(sample.stamp * 1e9));
      measured.pose.pose.orientation = quaternion(yaw);
      measured.pose.covariance[35] = variance;
      trial_heading_->publish(measured);
    }
    const auto current = filter_.getState().theta();
    const auto unwrapped = current + std::remainder(yaw - current, 2 * pi);
    if (!heading_seeded_) {
      const auto state = filter_.getState();
      filter_.setState(state.x_pos(), state.y_pos(), unwrapped, speed_, omega_);
    } else {
      filter_.updateOrientation(unwrapped, variance);
    }
    heading_seeded_ = true;
    if (absolute) {
      absolute_heading_ = sample;
    } else if (anchor_heading(yaw, variance, sample) && accepted_heading_ && !tracked_heading_fault()) {
      accepted_heading_->publish(measured);
    }
  }
  /// Append a motion observation and bound history by both sample and arrival time.
  void record_motion(MotionHistory& history, const Sample& sample, double value) {
    history.push_back({sample, value});
    const double keep = 2 * std::min(max_age_, course_motion_window);
    while (sample.stamp - history.front().observation.stamp > keep ||
           std::chrono::duration<double>(sample.received - history.front().observation.received).count() > keep) {
      history.pop_front();
    }
  }
  /// Interpolate a rate only between fresh observations with continuous timing.
  std::optional<double> motion_at(const MotionHistory& history, double stamp, double window) const {
    const auto after = std::lower_bound(history.begin(), history.end(), stamp, [](const auto& motion, double epoch) {
      return motion.observation.stamp < epoch;
    });
    if (after == history.end() || after == history.begin()) return std::nullopt;
    const auto before = std::prev(after);
    if (!continuous(before->observation, after->observation, window) ||
        !fresh(before->observation, 2 * window) || !fresh(after->observation, window)) {
      return std::nullopt;
    }
    const double elapsed = after->observation.stamp - before->observation.stamp;
    return before->value + (after->value - before->value) * ((stamp - before->observation.stamp) / elapsed);
  }
  /// Limit the heading alignment interval by the configured sensor age.
  double heading_window() const { return std::min(max_age_, heading_motion_window); }

  /// Check that wheel yaw history starts early enough and still has a fresh tail.
  bool wheel_yaw_available(double stamp) const {
    return !heading_wheels_.empty() && stamp >= heading_wheels_.front().observation.stamp &&
           fresh(heading_wheels_.back().observation, heading_window());
  }

  /// Test sample and arrival gaps against the same continuity window.
  bool continuous(const Sample& before, const Sample& after, double window) const {
    return before.stamp >= 0 && after.stamp - before.stamp <= window &&
           std::chrono::duration<double>(after.received - before.received).count() <= window;
  }

  /// Drop the heading track and retain its failure reason for status reports.
  void lose_tracked_heading(const char* fault) {
    tracked_heading_.reset();
    last_heading_fault_ = fault;
  }

  /// Seed independent heading tracking from a fresh, precise yaw backed by wheel observations.
  bool anchor_heading(double yaw, double variance, const Sample& sample) {
    if (!fresh(sample, heading_window()) || !wheel_yaw_available(sample.stamp) || !std::isfinite(variance) ||
        variance <= 0 || variance >= max_heading_uncertainty * max_heading_uncertainty) return false;
    heading_seeded_ = true;
    tracked_heading_ = TrackedHeading{sample, yaw, std::sqrt(variance)};
    last_heading_fault_ = "HEADING_UNCONFIRMED";
    update_tracked_heading();
    return tracked_heading_.has_value();
  }

  /// Bound angular error growth in radians per second from residual bias and scale uncertainty.
  static double gyro_error_rate(double gyro) {
    return gyro_residual_bias + gyro_scale_uncertainty * std::abs(gyro);
  }

  /// Integrate gyro samples as wheel data arrives, dropping confidence on gaps or inconsistent turns.
  void update_tracked_heading() {
    if (!tracked_heading_) return;
    const double window = heading_window();
    auto& track = *tracked_heading_;
    for (const auto& gyro : heading_gyros_) {
      const auto& sample = gyro.observation;
      if (sample.stamp <= track.through.stamp) continue;
      if (sample.stamp > wheel_.stamp) break;  // wait for the wheel observation bracketing the gyro
      const auto wheel = motion_at(heading_wheels_, sample.stamp, window);
      if (!wheel || !continuous(track.through, sample, window)) {
        lose_tracked_heading("HEADING_MOTION_STALE");
        return;
      }
      const double dt = sample.stamp - track.through.stamp;
      // Compare short averages because encoder ticks quantize yaw rate. Wheel
      // slip can also change the magnitude of a corroborated, same-sign turn.
      const double weight = std::min(dt / heading_rate_filter_time, 1.0);
      track.average_gyro += weight * (gyro.value - track.average_gyro);
      track.average_wheel += weight * (*wheel - track.average_wheel);
      const double shared_rate = track.average_gyro * track.average_wheel > 0
                                     ? std::min(std::abs(track.average_gyro), std::abs(track.average_wheel)) : 0.0;
      const double disagreement =
          std::max(0.0, std::abs(track.average_gyro - track.average_wheel) - wheel_slip_allowance * shared_rate);
      if (disagreement > max_unmatched_yaw_rate) {
        lose_tracked_heading("HEADING_MOTION_DISAGREEMENT");
        return;
      }
      track.yaw += gyro.value * dt;
      // Allow for residual bias, scale error and the observed disagreement.
      // Treat the error as accumulating coherently, including at a standstill.
      track.uncertainty += (gyro_error_rate(gyro.value) + disagreement) * dt;
      track.through = sample;
    }
    if (!fresh(track.through, window) || !fresh(wheel_, window) || !fresh(imu_, window))
      lose_tracked_heading("HEADING_MOTION_STALE");
    else if (track.uncertainty >= max_heading_uncertainty)
      lose_tracked_heading("HEADING_CONFIDENCE_EXHAUSTED");
  }

  /// Return a tracking fault or null after comparing heading estimates at a common epoch.
  const char* tracked_heading_fault() {
    if (!tracked_heading_) return last_heading_fault_;
    const auto& track = *tracked_heading_;
    auto through = track.through;
    auto yaw = track.yaw;
    auto uncertainty = track.uncertainty;
    // The EKF has already integrated gyro samples still waiting for a later
    // wheel sample. Compare the headings at the same epoch. Until the wheel
    // bracket arrives, charge the full mismatch to the latest wheel rate.
    for (const auto& gyro : heading_gyros_) {
      if (gyro.observation.stamp <= through.stamp) continue;
      if (!continuous(through, gyro.observation, heading_window()) || heading_wheels_.empty())
        return "HEADING_MOTION_STALE";
      const auto dt = gyro.observation.stamp - through.stamp;
      yaw += gyro.value * dt;
      uncertainty += (gyro_error_rate(gyro.value) + std::abs(gyro.value - heading_wheels_.back().value)) * dt;
      through = gyro.observation;
    }
    const auto residual = std::abs(std::remainder(filter_.getState().theta() - yaw, 2 * pi));
    return uncertainty + residual < max_heading_uncertainty ? nullptr : "HEADING_CONFIDENCE_EXHAUSTED";
  }
  /// Match GNSS course to a fix and interpolated motion before correcting for the antenna offset.
  void update_course() {
    if (!course_) return;
    const double stamp = course_stamp_.stamp;
    const double window = std::min(max_age_, course_motion_window);
    if (!fresh(course_stamp_, window) || stamp < last_fix_input_.stamp) {
      course_.reset();
      return;
    }
    // Both GNSS messages describe the same receiver epoch. A course may
    // arrive before either its fix or the following encoder/gyro observation.
    if (!fix_good_ || stamp != fix_.stamp || wheel_.stamp < stamp || imu_.stamp < stamp) return;
    const auto course = std::exchange(course_, std::nullopt);
    // A course standard deviation below atan(1/4) is the same directional
    // confidence required by the four-sigma GNSS velocity gate.
    constexpr double max_course_variance = 0.06;
    if (stamp - course_motion_since_ < window ||
        course->header.frame_id.empty() || course->header.frame_id != course_fix_frame_ ||
        !std::isfinite(course->course_rad) || !std::isfinite(course->variance_rad2) ||
        !std::isfinite(course->speed_mps) || course->variance_rad2 <= 0 ||
        course->variance_rad2 > max_course_variance || course->speed_mps < course_min_speed) return;
    // The encoder history restarts after a stop, reversal, or missing sample.
    // Interpolate only inside that continuous direction and the low-rate gyro history.
    const auto speed = motion_at(course_wheels_, stamp, window);
    const auto omega = motion_at(course_gyros_, stamp, window);
    if (!speed || !omega) return;
    // Remove the direction of antenna velocity in the body frame. This
    // accounts for the lever arm and reverses the course during backing up.
    const double forward = *speed - *omega * offset_y_;
    const double lateral = *omega * offset_x_;
    if (std::abs(forward) < course_min_speed || std::signbit(forward) != std::signbit(*speed)) return;
    const double antenna_speed = std::hypot(forward, lateral);
    if (std::abs(course->speed_mps - antenna_speed) > std::max(0.05, 0.35 * antenna_speed)) return;
    heading(course->course_rad + course_grid_convergence_ - std::atan2(lateral, forward),
            course->variance_rad2, course_stamp_);
  }
  struct Anchor {
    double x, y, variance, yaw, distance;
  };
  struct Recovery {
    double x, y, stamp;
    unsigned count;
  };
  /// Require three consistent fixes near the wheel and IMU prediction after a GNSS outage.
  bool reacquired(double x, double y, double stamp) {
    const auto& state = filter_.getState();
    const auto yaw = state.theta();
    const auto predicted_x = state.x_pos() + std::cos(yaw) * offset_x_ - std::sin(yaw) * offset_y_;
    const auto predicted_y = state.y_pos() + std::sin(yaw) * offset_x_ + std::cos(yaw) * offset_y_;
    if (!fresh(imu_, max_age_) || !fresh(wheel_, max_age_) ||
        std::hypot(x - predicted_x, y - predicted_y) > 6 * max_sigma_ + std::min(1.0, 0.12 * travel_since_fix_)) {
      recovery_.reset();
      return false;
    }
    unsigned count = 1;
    if (recovery_) {
      const auto elapsed = stamp - recovery_->stamp;
      if (elapsed > 0 && elapsed <= max_age_ &&
          std::hypot(x - recovery_->x, y - recovery_->y) <= max_speed_ * elapsed + 3 * max_sigma_) {
        count += recovery_->count;
      }
    }
    recovery_ = Recovery{x, y, stamp, count};
    return count >= 3;
  }
  /// Gate a position update by uncertainty and travel, then test straight-line motion for heading.
  bool position(const builtin_interfaces::msg::Time& stamp, double x, double y, double varx, double vary) {
    if (!accept(last_fix_input_, stamp)) return false;
    fix_good_ = false;
    const double variance = std::max(varx, vary);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(varx) || !std::isfinite(vary) || varx <= 0 ||
        vary <= 0 || variance > max_sigma_ * max_sigma_) {
      baseline_.reset();
      recovery_.reset();
      return false;
    }
    // Both estimators receive the measured GNSS observations before the
    // reference filter rejects outliers or updates its state. A receiver on
    // a lever arm needs independently observed yaw for the base measurement.
    if (trial_fix_ && ((offset_x_ == 0 && offset_y_ == 0) ||
                       (last_measured_yaw_stamp_ >= 0 && last_fix_input_.stamp - last_measured_yaw_stamp_ >= 0 &&
                        last_fix_input_.stamp - last_measured_yaw_stamp_ < max_age_))) {
      PoseWithCovarianceStamped measured;
      measured.header.frame_id = "map";
      measured.header.stamp = stamp;
      const auto c = std::cos(last_measured_yaw_), s = std::sin(last_measured_yaw_);
      measured.pose.pose.position.x = x - c * offset_x_ + s * offset_y_;
      measured.pose.pose.position.y = y - s * offset_x_ - c * offset_y_;
      measured.pose.pose.orientation.w = 1;
      measured.pose.covariance[0] = varx;
      measured.pose.covariance[7] = vary;
      trial_fix_->publish(measured);
    }
    if (!seeded_) {
      filter_.setState(x - offset_x_, y - offset_y_, 0, speed_, omega_);
      seeded_ = true;
    } else {
      const double gap = last_fix_input_.stamp - fix_.stamp;
      if (fix_.stamp >= 0 && gap > max_age_ && !reacquired(x, y, last_fix_input_.stamp)) return false;
      const double travel = gap > max_age_ ? travel_since_fix_ : max_speed_ * std::max(0.0, gap);
      if (std::hypot(x - last_x_, y - last_y_) > travel + 6 * max_sigma_) {
        baseline_.reset();
        return false;
      }
    }
    filter_.updatePosition(x, y, variance);
    fix_ = last_fix_input_;
    position_accuracy_ = std::sqrt(variance);
    last_x_ = x;
    last_y_ = y;
    travel_since_fix_ = 0;
    recovery_.reset();
    fix_good_ = true;
    const double window = heading_window();
    if (wheel_yaw_available(fix_.stamp) && fresh(imu_, window) && std::abs(fix_.stamp - wheel_.stamp) <= window &&
        std::abs(fix_.stamp - imu_.stamp) <= window && fix_.stamp - course_motion_since_ >= window &&
        std::abs(speed_) >= course_min_speed && std::abs(omega_) <= course_max_yaw_rate &&
        std::abs(heading_wheels_.back().value) <= course_max_yaw_rate) {
      if (!baseline_ || std::abs(oyaw_ - baseline_->yaw) > 0.08)
        baseline_ = Anchor{x, y, variance, oyaw_, signed_distance_};
      const double dx = x - baseline_->x, dy = y - baseline_->y;
      const double d2 = dx * dx + dy * dy;
      const double max_variance = std::max(variance, baseline_->variance);
      if (d2 >= std::max(min_baseline_ * min_baseline_, 36 * max_variance)) {
        const double measured = std::sqrt(d2);
        const double traveled = std::abs(signed_distance_ - baseline_->distance);
        if (traveled >= 0.8 * min_baseline_ &&
            std::abs(measured - traveled) <= 0.15 * traveled + 3 * std::sqrt(max_variance)) {
          const double bend = std::abs(oyaw_ - baseline_->yaw);
          const double uncertainty = std::sqrt((variance + baseline_->variance) / d2) +
                                     bend * (1 + std::hypot(offset_x_, offset_y_) / measured);
          heading(std::atan2(dy, dx) + (speed_ < 0 ? pi : 0), uncertainty * uncertainty, fix_);
        }
        baseline_ = Anchor{x, y, variance, oyaw_, signed_distance_};
      }
    } else
      baseline_.reset();
    return true;
  }
  /// Advance filter and odometry on timed gyro samples paired with fresh wheel speed.
  void imu(const Imu& msg) {
    const double angular = msg.angular_velocity.z - gyro_bias_;
    if (!std::isfinite(angular) || std::abs(angular) > 12) return;
    const auto previous = imu_;
    const double prev = previous.stamp;
    if (!accept(imu_, msg.header.stamp)) return;
    omega_ = angular;
    if (std::abs(angular) > course_max_yaw_rate || !continuous(previous, imu_, heading_window()))
      baseline_.reset();
    record_motion(heading_gyros_, imu_, angular);
    update_tracked_heading();
    if (std::abs(angular) <= course_max_yaw_rate) record_motion(course_gyros_, imu_, angular);
    else course_gyros_.clear();
    const double dt = imu_.stamp - prev;
    if (prev < 0 || dt <= 0 || dt > max_age_ || !fresh(wheel_, max_age_)) {
      baseline_.reset();
      return;
    }
    filter_.predict(speed_, angular, dt);
    signed_distance_ += speed_ * dt;
    travel_since_fix_ += dt * (std::abs(speed_) + std::abs(angular) * std::hypot(offset_x_, offset_y_));
    filter_.updateSpeed(speed_, angular, 0.01);
    update_course();
    ox_ += speed_ * std::cos(oyaw_ + angular * dt / 2) * dt;
    oy_ += speed_ * std::sin(oyaw_ + angular * dt / 2) * dt;
    oyaw_ += angular * dt;
    auto header = msg.header;
    header.frame_id = "odom";
    nav_msgs::msg::Odometry odom;
    odom.header = header;
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = ox_;
    odom.pose.pose.position.y = oy_;
    odom.pose.pose.orientation = quaternion(oyaw_);
    odom.twist.twist.linear.x = speed_;
    odom.twist.twist.angular.z = angular;
    odom_pub_->publish(odom);
    tf_.sendTransform(transform(header, "base_link", ox_, oy_, oyaw_));
    if (!seeded_) return;
    const auto& state = filter_.getState();
    header.frame_id = "map";
    PoseWithCovarianceStamped pose;
    pose.header = header;
    pose.pose.pose.position.x = state.x_pos();
    pose.pose.pose.position.y = state.y_pos();
    pose.pose.pose.orientation = quaternion(state.theta());
    const auto& cov = filter_.getCovariance();
    constexpr int axes[] = {0, 1, 5};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) pose.pose.covariance[axes[i] * 6 + axes[j]] = cov(i, j);
    pose_pub_->publish(pose);
    const double angle = state.theta() - oyaw_;
    tf_.sendTransform(transform(header, "odom", state.x_pos() - std::cos(angle) * ox_ + std::sin(angle) * oy_,
                                state.y_pos() - std::sin(angle) * ox_ - std::cos(angle) * oy_, angle));
  }
  /// Publish independent validity flags for odometry, dock pose, position and heading.
  void publish_status() {
    update_course();
    update_tracked_heading();
    Status status;
    status.header.stamp = now();
    status.header.frame_id = "map";
    status.gnss_enabled = gps_enabled_;
    status.odometry_valid = fresh(wheel_, max_age_) && fresh(imu_, max_age_);
    status.dock_pose_valid = dock_aligned_ && contact_ && fresh(hardware_, max_age_) && status.odometry_valid;
    status.position_valid =
        gps_enabled_ && fix_good_ && fresh(fix_, max_age_) && fresh(wheel_, max_age_) && fresh(imu_, max_age_);
    const auto heading_fault = tracked_heading_fault();
    // Contact still identifies the saved berth when rotation feedback is
    // interrupted. Conversely, the corroborated heading can survive loss of
    // charge while GNSS is intentionally gated for local dock motion.
    const bool tracked = heading_fault == nullptr;
    status.heading_valid = (!gps_enabled_ && status.odometry_valid && tracked) ||
                           ((status.dock_pose_valid || status.position_valid) &&
                            (tracked || fresh(absolute_heading_, heading_age_)));
    status.position_accuracy = gps_enabled_ && fix_good_ && fresh(fix_, max_age_) ? position_accuracy_ : -1.0;
    if (!status.heading_valid && (status.position_valid || status.dock_pose_valid))
      status.fault_code = heading_fault;
    else if (!status.position_valid)
      status.fault_code = "POSITION_UNAVAILABLE";
    status_pub_->publish(status);
  }

  xbot::positioning::xbot_positioning_core filter_;
  tf2_ros::TransformBroadcaster tf_;
  double max_age_, max_sigma_, max_speed_, heading_age_, min_baseline_, offset_x_, offset_y_, gyro_bias_;
  double east_ = 0, northing_ = 0, speed_ = 0, omega_ = 0, ox_ = 0, oy_ = 0, oyaw_ = 0, last_x_ = 0, last_y_ = 0;
  bool north_ = true, local_input_ = false, gps_enabled_ = true, fix_good_ = false;
  bool contact_ = false, dock_aligned_ = false, seeded_ = false;
  bool heading_seeded_ = false;
  int zone_ = -1;
  Sample imu_, wheel_, last_fix_input_, fix_, velocity_, hardware_, dock_ref_, course_stamp_;
  std::optional<Course> course_;
  std::optional<Heading> vehicle_heading_;
  Sample vehicle_heading_stamp_;
  Sample absolute_heading_;
  double signed_distance_{};
  MotionHistory heading_wheels_, heading_gyros_;
  std::optional<TrackedHeading> tracked_heading_;
  const char* last_heading_fault_ = "HEADING_UNCONFIRMED";
  double position_accuracy_{NAN};
  MotionHistory course_wheels_, course_gyros_;
  std::string course_fix_frame_;
  double course_grid_convergence_{};
  double course_motion_since_{-1};
  std::optional<Anchor> baseline_;
  double travel_since_fix_{};
  std::optional<Recovery> recovery_;
  rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr trial_fix_, trial_heading_, accepted_heading_;
  double last_measured_yaw_{}, last_measured_yaw_stamp_{-1};
  rclcpp::Subscription<TwistStamped>::SharedPtr wheel_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr permit_sub_;
  rclcpp::Subscription<openmower_interfaces::msg::HardwareStatus>::SharedPtr hardware_sub_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr dock_sub_;
  rclcpp::Subscription<NavSatFix>::SharedPtr fix_sub_;
  rclcpp::Subscription<Course>::SharedPtr course_sub_;
  rclcpp::Subscription<Heading>::SharedPtr vehicle_heading_sub_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr local_sub_;
  rclcpp::Subscription<TwistWithCovarianceStamped>::SharedPtr velocity_sub_;
  rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr gate_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

/// Spin the reference localization node until ROS shutdown.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ReferenceNode>());
  rclcpp::shutdown();
  return 0;
}
