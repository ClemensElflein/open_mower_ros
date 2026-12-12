// SPDX-License-Identifier: GPL-3.0-or-later
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <memory>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <openmower_interfaces/msg/hardware_status.hpp>
#include <openmower_interfaces/msg/localization_status.hpp>
#include <openmower_interfaces/msg/perimeter.hpp>
#include <openmower_interfaces/srv/perimeter_control.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace {

using Follow = nav2_msgs::action::FollowPath;
using GoalHandle = rclcpp_action::ServerGoalHandle<Follow>;
using Velocity = geometry_msgs::msg::TwistStamped;
using Point = geometry_msgs::msg::Point;
using Odom = nav_msgs::msg::Odometry;
using Hardware = openmower_interfaces::msg::HardwareStatus;
using Localization = openmower_interfaces::msg::LocalizationStatus;
using Signal = openmower_interfaces::msg::Perimeter;
using Listen = openmower_interfaces::srv::PerimeterControl;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

/// Minimum usable side-coil magnitude for acquisition and wire tracking.
constexpr double min_signal = 5.0;
/// Straight travel speed in metres per second for wire maneuvers.
constexpr double linear_speed = 0.1;
/// Maximum commanded turn rate in radians per second.
constexpr double angular_speed = 0.5;
/// Required backing distance in metres before turning away from the station.
constexpr double reverse_distance = 0.5;
/// Forward clearance in metres after detecting the wire crossing.
constexpr double crossing_distance = 0.2;

/// Measure planar displacement in the odometry or path frame.
double distance(const Point& a, const Point& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

struct Mode {
  bool undock;
  int signal;
  double exit_distance;
};

/// Validate the controller name, signed wire selection and map-frame endpoint separation.
std::optional<Mode> parse(const Follow::Goal& request) {
  std::string_view id = request.controller_id;
  constexpr std::string_view dock = "perimeter_dock:";
  constexpr std::string_view undock = "perimeter_undock:";
  const bool reverse = id.starts_with(undock);
  if (!reverse && !id.starts_with(dock)) return {};
  id.remove_prefix(reverse ? undock.size() : dock.size());
  int signal = 0;
  const auto end = id.data() + id.size();
  const auto parsed = std::from_chars(id.data(), end, signal);
  if (parsed.ec != std::errc{} || parsed.ptr != end || signal == 0 || signal < -2 || signal > 2) return {};

  const auto& path = request.path;
  if (path.header.frame_id != "map" || path.poses.size() < 2) return {};
  const double length = distance(path.poses.front().pose.position, path.poses.back().pose.position);
  if (!std::isfinite(length) || length <= (reverse ? reverse_distance : 0.0) || length > 8.0) return {};
  return Mode{reverse, signal, length};
}

template <typename Message>
struct Observation {
  typename Message::ConstSharedPtr msg;
  int64_t stamp{};
  Clock::time_point received{};

  /// Retain only advancing ROS stamps and record local receipt time for freshness checks.
  void update(typename Message::ConstSharedPtr value) {
    const auto& time = value->header.stamp;
    if (time.sec < 0 || time.nanosec >= 1000000000U) return;
    const auto next = static_cast<int64_t>(time.sec) * 1000000000 + time.nanosec;
    if (next <= stamp) return;
    msg = std::move(value);
    stamp = next;
    received = Clock::now();
  }

  /// Bound stamp age and local receipt age to one second with limited future skew.
  bool fresh(int64_t now, Clock::time_point current) const {
    return msg && now - stamp >= -100000000 && now - stamp <= 1000000000 && current - received <= 1s;
  }
};

enum class Phase { Activate, Acquire, Cross, ClearWire, Reverse, Turn, Follow, Stop };

struct Run {
  /// Bind the accepted goal and derive the initial steering direction from the signal sign.
  Run(Mode selected, std::shared_ptr<GoalHandle> accepted)
      : mode(selected), handle(std::move(accepted)), direction(mode.signal > 0 ? 1 : -1) {
  }

  Mode mode;
  std::shared_ptr<GoalHandle> handle;
  int direction;
  const Clock::time_point started = Clock::now();
  Clock::time_point entered = started;
  Phase phase = Phase::Activate;
  Point start, previous;
  int64_t odom_stamp{};
  double phase_distance{};
  std::string hardware_session;
  int64_t contact_stamp{};
  unsigned contacts{};
  unsigned samples{};
  Clock::time_point followed_signal{};
  Clock::time_point turn_started{};
  double polarity{};
  double left_peak{}, right_peak{}, center_peak{};
  double last_angle{}, drift{};
  double linear{}, angular{};
  Follow::Result::SharedPtr result;
};

class PerimeterNode : public rclcpp::Node {
 public:
  /// Expose a perimeter FollowPath server with hardware, localization and coil feedback.
  PerimeterNode() : Node("perimeter") {
    dock_follow_distance_ = declare_parameter("dock_follow_distance", 2.0);
    if (!std::isfinite(dock_follow_distance_) || dock_follow_distance_ <= 0.0) {
      throw std::invalid_argument("dock_follow_distance must be positive and finite");
    }
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    velocity_ = create_publisher<Velocity>("perimeter/cmd_vel", qos);
    driver_ = create_client<Listen>("/mower_service/perimeter_listen");
    receiver_ = create_subscription<Signal>("/mower/perimeter", qos, [this](const Signal& sample) { signal(sample); });
    hardware_sub_ = create_subscription<Hardware>(
        "hardware/status", qos, [this](Hardware::ConstSharedPtr msg) { hardware_.update(std::move(msg)); });
    localization_sub_ = create_subscription<Localization>(
        "localization/status", qos, [this](Localization::ConstSharedPtr msg) { localization_.update(std::move(msg)); });
    odom_sub_ =
        create_subscription<Odom>("odom", qos, [this](Odom::ConstSharedPtr msg) { odom_.update(std::move(msg)); });

    action_ = rclcpp_action::create_server<Follow>(
        this, "perimeter/follow_path",
        [this](const rclcpp_action::GoalUUID&, Follow::Goal::ConstSharedPtr goal) {
          if (run_ || disable_needed_ || !parse(*goal)) return rclcpp_action::GoalResponse::REJECT;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<GoalHandle>& goal) {
          if (!run_ || goal != run_->handle) return rclcpp_action::CancelResponse::REJECT;
          stop(Follow::Result::NONE, "Perimeter action canceled.");
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<GoalHandle> goal) {
          const auto mode = *parse(*goal->get_goal());
          run_.emplace(mode, std::move(goal));
          publish();
        });
    // The default mutually exclusive callback group serializes goal ownership, sensor samples and service requests.
    timer_ = create_wall_timer(50ms, [this] { tick(); });
  }

 private:
  using Request = rclcpp::Client<Listen>::FutureAndRequestId;

  /// Publish a stamped base-frame velocity request, defaulting to standstill.
  void publish(double linear = 0, double angular = 0) {
    Velocity command;
    command.header.stamp = now();
    command.header.frame_id = "base_link";
    command.twist.linear.x = linear;
    command.twist.angular.z = angular;
    velocity_->publish(command);
  }

  /// Ask the perimeter driver to select a wire asynchronously. Zero disables listening.
  Request listen(uint8_t selection) {
    auto request = std::make_shared<Listen::Request>();
    request->listen_on = selection;
    return driver_->async_send_request(request);
  }

  /// Start a new phase with its own time and distance counters.
  void phase(Phase next, Clock::time_point current) {
    run_->phase = next;
    run_->entered = current;
    run_->phase_distance = 0;
  }

  /// Publish zero velocity, preserve the first result and schedule listener shutdown.
  void stop(uint16_t code, const char* reason) {
    publish();
    if (run_->phase == Phase::Stop) return;
    phase(Phase::Stop, Clock::now());
    if (activation_) {
      driver_->remove_pending_request(*activation_);
      activation_.reset();
    }
    run_->result = std::make_shared<Follow::Result>();
    run_->result->error_code = code;
    run_->result->error_msg = reason;
    disable_needed_ = true;
    next_disable_ = {};
  }

  /// Poll shutdown acknowledgement and retry unresolved disable requests once per second.
  void disable(Clock::time_point current) {
    if (deactivation_ && deactivation_->wait_for(0s) == std::future_status::ready) {
      try {
        deactivation_->get();
        disable_needed_ = false;
      } catch (const std::exception& error) {
        RCLCPP_WARN(get_logger(), "The perimeter listener did not confirm shutdown: %s", error.what());
      }
      deactivation_.reset();
    }
    if (!disable_needed_ || current < next_disable_) return;
    if (deactivation_) {
      driver_->remove_pending_request(*deactivation_);
      deactivation_.reset();
    }
    next_disable_ = current + 1s;
    if (driver_->service_is_ready()) {
      try {
        deactivation_.emplace(listen(0));
      } catch (const std::exception& error) {
        RCLCPP_WARN(get_logger(), "Cannot disable the perimeter listener: %s", error.what());
      }
    }
  }

  /// Hold zero velocity and resolve the action after listener shutdown or its deadline.
  void finish(Clock::time_point current) {
    publish();
    if (disable_needed_ && current - run_->entered < 1s) return;
    auto& run = *run_;
    if (run.handle->is_canceling()) {
      run.handle->canceled(run.result);
    } else if (run.result->error_code != Follow::Result::NONE) {
      run.handle->abort(run.result);
    } else if (disable_needed_) {
      run.result->error_code = Follow::Result::CONTROLLER_TIMED_OUT;
      run.result->error_msg = "The perimeter listener did not confirm shutdown.";
      run.handle->abort(run.result);
    } else {
      run.handle->succeed(run.result);
    }
    run_.reset();
  }

  /// Request the selected wire and enter acquisition on a timely driver response.
  void activate(Clock::time_point current) {
    if (current - run_->started >= 2s) {
      stop(Follow::Result::CONTROLLER_TIMED_OUT, "The perimeter listener did not respond.");
      return;
    }
    try {
      if (!activation_ && driver_->service_is_ready()) {
        activation_.emplace(listen(static_cast<uint8_t>(std::abs(run_->mode.signal))));
      }
      if (activation_ && activation_->wait_for(0s) == std::future_status::ready) {
        activation_->get();
        activation_.reset();
        phase(Phase::Acquire, current);
      }
    } catch (const std::exception&) {
      stop(Follow::Result::UNKNOWN, "The perimeter listener could not start.");
    }
  }

  /// Reject invalid or weak coil measurements and count valid samples toward acquisition.
  void signal(const Signal& sample) {
    if (!run_ || run_->phase == Phase::Activate || run_->phase == Phase::Stop) return;
    if (!std::isfinite(sample.left) || !std::isfinite(sample.center) || !std::isfinite(sample.right) ||
        std::max(std::abs(sample.left), std::abs(sample.right)) < min_signal) {
      stop(Follow::Result::NO_VALID_CONTROL, "Invalid or weak perimeter signal.");
      return;
    }
    signal_ = sample;
    signal_received_ = Clock::now();
    if (run_->samples < 5) ++run_->samples;
  }

  /// Require fresh drive authority, clear emergencies and local odometry with GNSS disabled.
  bool ready(int64_t stamp, Clock::time_point current) const {
    return hardware_.fresh(stamp, current) && hardware_.msg->online && hardware_.msg->drive_ready &&
           hardware_.msg->emergency_known && !hardware_.msg->emergency_active && !hardware_.msg->emergency_latched &&
           !hardware_.msg->session_id.empty() && localization_.fresh(stamp, current) &&
           localization_.msg->odometry_valid && !localization_.msg->gnss_enabled && odom_.fresh(stamp, current) &&
           odom_.msg->header.frame_id == "odom" && odom_.msg->child_frame_id == "base_link" &&
           std::isfinite(odom_.msg->pose.pose.position.x) && std::isfinite(odom_.msg->pose.pose.position.y);
  }

  /// Select the inside coil according to the current travel direction.
  double inner() const {
    return run_->direction > 0 ? signal_.left : signal_.right;
  }

  /// Establish an odometry and hardware baseline, then qualify dock contact or calibrate wire polarity.
  void acquire(Clock::time_point current) {
    if (!driver_->service_is_ready()) {
      stop(Follow::Result::UNKNOWN, "The perimeter listener disconnected.");
      return;
    }
    if (current - run_->entered >= 10s) {
      stop(Follow::Result::CONTROLLER_TIMED_OUT, "Timed out acquiring perimeter signal and local odometry.");
      return;
    }
    auto& run = *run_;
    if (run.samples < 5 || current - signal_received_ > 1s || !ready(now().nanoseconds(), current)) return;
    if (run.mode.undock && !hardware_.msg->dock_contact) {
      stop(Follow::Result::NO_VALID_CONTROL, "Perimeter undocking requires verified station contact at the start.");
      return;
    }

    run.start = run.previous = odom_.msg->pose.pose.position;
    run.odom_stamp = odom_.stamp;
    run.hardware_session = hardware_.msg->session_id;
    if (run.mode.undock) {
      phase(Phase::Reverse, current);
      return;
    }
    // Both side coils start outside the wire. The signs after calibration represent inside and outside.
    run.polarity = signal_.left < 0 ? 1 : -1;
    run.left_peak = -run.polarity * signal_.left;
    run.right_peak = -run.polarity * signal_.right;
    run.center_peak = std::max(min_signal, std::abs(static_cast<double>(signal_.center)));
    if (run.left_peak < min_signal || run.right_peak < min_signal) {
      stop(Follow::Result::NO_VALID_CONTROL, "Cannot calibrate docking outside the perimeter wire.");
      return;
    }
    phase(Phase::Cross, current);
  }

  /// Accumulate distance once per odometry stamp and stop on implausible displacement.
  bool measure() {
    auto& run = *run_;
    if (odom_.stamp == run.odom_stamp) return true;
    const auto& position = odom_.msg->pose.pose.position;
    const auto increment = distance(position, run.previous);
    const auto elapsed = (odom_.stamp - run.odom_stamp) * 1e-9;
    if (increment > 0.25 * elapsed + 0.025) {
      stop(Follow::Result::TF_ERROR, "Local odometry jumped during perimeter motion.");
      return false;
    }
    run.phase_distance += increment;
    run.previous = position;
    run.odom_stamp = odom_.stamp;
    return true;
  }

  /// Steer from normalized coil readings and stop on exit distance, excessive travel or turn timeout.
  void follow(Clock::time_point current) {
    auto& run = *run_;
    if (run.mode.undock) {
      if (!hardware_.msg->dock_contact && distance(run.start, run.previous) >= run.mode.exit_distance) {
        stop(Follow::Result::NONE, "");
        return;
      }
    } else if (run.phase_distance >= dock_follow_distance_) {
      stop(Follow::Result::FAILED_TO_MAKE_PROGRESS, "The dock was not detected within the wire-follow distance.");
      return;
    }

    if (run.followed_signal != signal_received_) {
      const auto elapsed = std::chrono::duration<double>(signal_received_ - run.followed_signal).count();
      const auto left = run.polarity * signal_.left / run.left_peak;
      const auto right = run.polarity * signal_.right / run.right_peak;
      const auto inside = run.direction > 0 ? left : right;
      const auto outside = run.direction > 0 ? right : left;

      if (outside > 0 || inside < 0) {
        const auto turn = (outside > 0 ? -1 : 1) * run.direction * angular_speed;
        if (run.linear != 0 || run.angular != turn || run.turn_started == Clock::time_point{}) {
          run.turn_started = current;
        }
        run.linear = 0;
        run.angular = turn;
      } else {
        run.center_peak = std::max(run.center_peak, std::abs(static_cast<double>(signal_.center)));
        // The coils are 0.11 m apart laterally from center and 0.40 m ahead of the rear axis.
        const auto angle = -run.direction * (0.11 / 0.40) * run.polarity * signal_.center / run.center_peak;
        if (run.linear != 0 && elapsed > 0) {
          const auto ratio = std::exp(-elapsed / 5.0);
          const auto drift = -run.angular + (angle - run.last_angle) / elapsed;
          run.drift = std::clamp(ratio * run.drift + (1 - ratio) * drift, -angular_speed, angular_speed);
        }
        run.linear = linear_speed;
        run.angular = std::clamp(run.drift + angle / 2, -angular_speed, angular_speed);
        run.last_angle = angle;
        run.turn_started = {};
      }
      run.followed_signal = signal_received_;
    }

    if (run.turn_started != Clock::time_point{} && current - run.turn_started >= 24s) {
      stop(Follow::Result::FAILED_TO_MAKE_PROGRESS, "Could not realign with the perimeter wire.");
      return;
    }
    publish(run.linear, run.angular);
  }

  /// Recheck motion prerequisites and progress through the active docking or departure phase.
  void move(Clock::time_point current) {
    auto& run = *run_;
    if (!driver_->service_is_ready()) {
      stop(Follow::Result::UNKNOWN, "The perimeter listener disconnected.");
      return;
    }
    if (!ready(now().nanoseconds(), current) || hardware_.msg->session_id != run.hardware_session) {
      stop(Follow::Result::TF_ERROR, "Drive feedback or valid local odometry was lost.");
      return;
    }
    // Distinct hardware observations qualify contact. Hold motion on the first observation.
    if (!run.mode.undock && hardware_.msg->dock_contact) {
      if (hardware_.stamp != run.contact_stamp) {
        run.contact_stamp = hardware_.stamp;
        ++run.contacts;
      }
      if (run.contacts >= 2)
        stop(Follow::Result::NONE, "");
      else
        publish();
      return;
    }
    run.contacts = 0;
    if (current - signal_received_ > 1s) {
      stop(Follow::Result::NO_VALID_CONTROL, "Perimeter signal became stale.");
      return;
    }
    if (!measure()) return;
    const auto elapsed = current - run.entered;

    switch (run.phase) {
      case Phase::Cross:
        if (run.polarity * signal_.left > 0 || run.polarity * signal_.right > 0) {
          phase(Phase::ClearWire, current);
        } else if (elapsed >= 30s) {
          stop(Follow::Result::FAILED_TO_MAKE_PROGRESS, "The perimeter wire was not found.");
          return;
        }
        publish(linear_speed);
        break;
      case Phase::ClearWire:
        if (run.phase_distance >= crossing_distance) {
          phase(Phase::Follow, current);
          follow(current);
        } else if (elapsed >= 10s) {
          stop(Follow::Result::FAILED_TO_MAKE_PROGRESS, "The mower could not clear the perimeter wire.");
        } else {
          publish(linear_speed);
        }
        break;
      case Phase::Reverse:
        if (distance(run.start, run.previous) >= reverse_distance) {
          run.polarity = inner() < 0 ? -1 : 1;
          run.left_peak = run.polarity * signal_.left;
          run.right_peak = run.polarity * signal_.right;
          run.center_peak = std::max(min_signal, std::abs(static_cast<double>(signal_.center)));
          phase(Phase::Turn, current);
          publish(0, run.direction * angular_speed);
        } else if (elapsed >= 15s) {
          stop(Follow::Result::FAILED_TO_MAKE_PROGRESS, "The measured reversal did not clear the charging station.");
        } else {
          publish(-linear_speed);
        }
        break;
      case Phase::Turn:
        run.left_peak = std::max(run.left_peak, run.polarity * signal_.left);
        run.right_peak = std::max(run.right_peak, run.polarity * signal_.right);
        run.center_peak = std::max(run.center_peak, std::abs(static_cast<double>(signal_.center)));
        if (run.polarity * inner() < 0) {
          if (run.left_peak < min_signal || run.right_peak < min_signal) {
            stop(Follow::Result::NO_VALID_CONTROL, "Cannot calibrate both perimeter coils during the inward turn.");
            return;
          }
          run.direction = -run.direction;
          phase(Phase::Follow, current);
          follow(current);
        } else if (elapsed >= 24s) {
          stop(Follow::Result::FAILED_TO_MAKE_PROGRESS, "Could not turn inwards onto the perimeter wire.");
        } else {
          publish(0, run.direction * angular_speed);
        }
        break;
      case Phase::Follow: follow(current); break;
      default: break;
    }
  }

  /// Advance listener control and motion while enforcing the overall action deadline.
  void tick() {
    const auto current = Clock::now();
    disable(current);
    if (!run_) return;
    if (run_->phase == Phase::Stop) {
      finish(current);
    } else if (current - run_->started >= 180s) {
      stop(Follow::Result::TIMEOUT, "Perimeter action exceeded its overall time limit.");
    } else if (run_->phase == Phase::Activate) {
      activate(current);
    } else if (run_->phase == Phase::Acquire) {
      acquire(current);
    } else {
      move(current);
    }
  }

  double dock_follow_distance_;
  Observation<Hardware> hardware_;
  Observation<Localization> localization_;
  Observation<Odom> odom_;
  std::optional<Run> run_;
  Signal signal_;
  Clock::time_point signal_received_{};
  bool disable_needed_{};
  Clock::time_point next_disable_{};
  std::optional<Request> activation_, deactivation_;

  rclcpp::Publisher<Velocity>::SharedPtr velocity_;
  rclcpp::Client<Listen>::SharedPtr driver_;
  rclcpp::Subscription<Signal>::SharedPtr receiver_;
  rclcpp::Subscription<Hardware>::SharedPtr hardware_sub_;
  rclcpp::Subscription<Localization>::SharedPtr localization_sub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp_action::Server<Follow>::SharedPtr action_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

/// Serve perimeter docking and undocking goals until ROS shutdown.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerimeterNode>());
  rclcpp::shutdown();
  return 0;
}
