#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <numbers>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <type_traits>
#include <utility>

#include "openmower_mission/node.hpp"
#include "openmower_mission/undock.hpp"

namespace openmower_mission {
namespace {

using namespace std::chrono_literals;
/// Grace interval for the usual result callback after terminal status appears.
constexpr auto kResultRetryDelay = 250ms;
/// Maximum wait for a terminal goal's result before reporting missing completion evidence.
constexpr auto kResultTimeout = 2s;
/// Initial spacing between cancellation attempts for a journaled goal.
constexpr auto kRecoveryCancelInterval = 500ms;
/// Retry spacing after the initial burst of cancellation requests.
constexpr auto kRecoverySlowInterval = 4s;
/// Lifetime of an unanswered cancellation request before it can be replaced.
constexpr auto kRecoveryReplyTimeout = 1s;
/// Number of cancellation attempts at the initial retry rate.
constexpr unsigned kFastRecoveryAttempts = 5;
/// Cancellation attempt budget for each newly observed goal phase.
constexpr unsigned kRecoveryAttempts = 12;
/// Maximum wait for the transform of a queued controller pose.
constexpr auto kTrackingTransformWait = 200ms;
/// Upper bound on ordered observations waiting for transforms.
constexpr std::size_t kMaxPendingTrackingObservations = 16;
/// Target distance in metres for each approach recovery leg.
constexpr double kRecoveryDistance = 0.18;
/// Speed magnitude in metres per second for approach recovery.
constexpr double kRecoverySpeed = 0.08;

/// Project a ROS pose onto the planar tracking coordinates.
Point point(const geometry_msgs::msg::Pose& pose) {
  return {pose.position.x, pose.position.y};
}

/// Check the position tolerance and a wrapped yaw error within 0.35 radians.
bool aligned(const geometry_msgs::msg::Pose& actual, const geometry_msgs::msg::Pose& target, double tolerance) {
  return distance(point(actual), point(target)) <= tolerance &&
         std::abs(std::remainder(yaw(actual) - yaw(target), 2 * std::numbers::pi)) <= 0.35;
}

/// Serialize a goal UUID as fixed-width lowercase hexadecimal for the checkpoint.
std::string uuid_text(const rclcpp_action::GoalUUID& id) {
  std::ostringstream result;
  result << std::hex << std::setfill('0');
  for (const auto byte : id) result << std::setw(2) << static_cast<unsigned int>(byte);
  return result.str();
}

/// Recognize succeeded, cancelled or aborted ROS action statuses.
bool terminal_status(std::int8_t status) {
  using Status = action_msgs::msg::GoalStatus;
  return status >= Status::STATUS_SUCCEEDED && status <= Status::STATUS_ABORTED;
}

/// Preserve fractional seconds when comparing configured timeouts with steady durations.
std::chrono::duration<double> seconds(double duration) {
  return std::chrono::duration<double>(duration);
}

}  // namespace

void MissionNode::tick() {
  observe_graph();
  const auto current = Clock::now();
  request_map();
  poll_navigation();
  if (checkpoint_write_.valid() && checkpoint_write_.wait_for(0s) == std::future_status::ready &&
      !finish_checkpoint_write()) {
    pause("CHECKPOINT_UNAVAILABLE", "Could not durably write the mission checkpoint.");
  }
  if (!recovery_action_.empty()) recover_goal();
  const auto c = conditions();
  if (state_ != State::Emergency && (!c.hardware_fresh || !c.emergency_clear) && current - started_ > 3s) {
    trip("HARDWARE_STATUS_UNKNOWN", hardware_ ? "Check the freshness and emergency state of the hardware link."
                                              : "No hardware status was received. Check that the hardware adapter is connected.");
  }
  if (state_ == State::Emergency && ack_pending_ && current > ack_deadline_) {
    if (ack_request_id_) ack_client_->remove_pending_request(*ack_request_id_);
    ack_request_id_.reset();
    ack_pending_ = false;
    transition_to(State::Emergency, "HARDWARE_ACKNOWLEDGEMENT_TIMEOUT",
                  "Wait for the hardware service and acknowledge again.");
  }
  if (state_ == State::Emergency && ack_confirm_after_) {
    if (!hardware_fresh() || hardware_->session_id != ack_session_) {
      ack_confirm_after_.reset();
      transition_to(State::Emergency, "ACKNOWLEDGEMENT_EVIDENCE_LOST",
                    "Wait for fresh hardware and acknowledge again.");
    } else if (rclcpp::Time(hardware_->header.stamp) > *ack_confirm_after_ && hardware_->emergency_known &&
               !hardware_->emergency_active && !hardware_->emergency_latched) {
      checkpoint_.emergency_latched = false;
      ack_confirm_after_.reset();
      if (persist()) {
        advance(Event::EmergencyCleared, "EMERGENCY_ACKNOWLEDGED", "Issue a separate command to move.");
      } else {
        checkpoint_.emergency_latched = true;
        transition_to(State::Emergency, "CHECKPOINT_UNAVAILABLE", "Cannot durably acknowledge the emergency.");
      }
    } else if (current > ack_deadline_) {
      ack_confirm_after_.reset();
      transition_to(State::Emergency, "ACKNOWLEDGEMENT_UNCONFIRMED", "The physical stop has not been confirmed clear.");
    }
  }

  if (goal_ && !await_terminal_result(current)) {
    if (goal_->cancelling && current >= goal_->cancel_deadline) {
      auto stop_callbacks = goal_->stop_callbacks;
      if (begin_recovery()) {
        if (stop_callbacks) stop_callbacks();
        if (state_ != State::Emergency) {
          auto_armed_ = auto_return_ = resume_after_charge_ = false;
          readiness_since_ = {};
          pause("ACTION_CANCEL_TIMEOUT", "Checking the recorded goal for terminal evidence.");
        }
      }
    } else if (!goal_->cancelling && current >= goal_->deadline) {
      if (state_ == State::Transit && goal_->accepted) {
        goal_->retry_on_timeout = true;
        cancel_goal();
        transition_to(state_, "APPROACH_ACTION_TIMEOUT", "Waiting for the approach goal to stop before retrying.");
      } else {
        pause("ACTION_TIMEOUT", "The owned action exceeded its deadline.");
      }
    }
  }

  if (rain_mode_ != 0 && hardware_fresh() && hardware_->rain) {
    if (rain_started_ == Clock::time_point{}) rain_started_ = current;
    if (current - rain_started_ >= seconds(rain_debounce_seconds_)) {
      rain_hold_ = true;
      if (rain_mode_ == 2) {
        dry_after_ = current + std::chrono::duration_cast<Clock::duration>(seconds(rain_delay_seconds_));
      }
      if (rain_mode_ == 3) auto_armed_ = resume_after_charge_ = false;
    }
  } else {
    rain_started_ = {};
    if (current >= dry_after_) rain_hold_ = false;
  }

  if (manual_mowing_) {
    const auto current_conditions = conditions();
    if (!current_conditions.manual_input) {
      stop_manual_mowing("MANUAL_INPUT_EXPIRED");
    } else if (!manual_blade_confirmed_ && !current_conditions.blade_feedback) {
      stop_manual_mowing("BLADE_SPINUP_FEEDBACK_UNAVAILABLE");
    } else if (!current_conditions.hardware_fresh || !current_conditions.emergency_clear ||
               !current_conditions.mower_enabled || !current_conditions.blade_feedback ||
               !current_conditions.drive_ready || !current_conditions.position_ready ||
               !current_conditions.heading_ready || current_conditions.dock_contact || current_conditions.rain_hold ||
               current_conditions.power_hold || (manual_blade_confirmed_ && !blade_running())) {
      stop_manual_mowing("MANUAL_MOWING_INTERLOCK");
    } else if (!manual_blade_confirmed_) {
      if (const auto fault = blade_spinup_fault(); !fault.empty()) {
        stop_manual_mowing(std::string(fault));
      } else if (blade_spinup_confirmed()) {
        manual_blade_confirmed_ = true;
        blade_spinup_.reset();
      }
    }
  }

  const bool running = is_job_state(state_) || is_dock_state(state_);
  const bool waiting_for_result = goal_ && goal_->terminal_since != Clock::time_point{};
  if (running && Clock::now() - map_observed_ > 5s) {
    pause("MAP_UNAVAILABLE", "The map service has not confirmed the current revision.");
  } else if (goal_ && is_navigation_state(state_) && !c.navigation_ready) {
    pause("NAVIGATION_NOT_READY", "The navigation lifecycle manager stopped reporting active nodes.");
  } else if (running && !c.drive_ready) {
    pause("DRIVE_NOT_READY", "The hardware reported that the drive is unavailable.");
  } else if (is_job_state(state_) && !redocking_ && !test_ && c.manual_pause) {
    auto_return_ = c.has_dock;
    pause("MANUAL_MOWING_HOLD", "Mowing was held by the operator.");
  } else if (needs_global_fix(state_) && wait_for_global_fix()) {
    // All motion stays inhibited until the fix and owned-action state are resolved.
  } else if ((state_ == State::DockApproach || state_ == State::Undocking) && !c.odometry_ready) {
    pause("LOCAL_ODOMETRY_STALE", "The local pose estimate is stale during docking or undocking.");
  } else if (state_ == State::Undocking && !redocking_ && !undock_motion_permitted_ && !c.heading_ready) {
    pause("LOCALIZATION_NOT_READY", "The heading was lost before leaving the dock. Resume after alignment.");
  } else if (is_job_state(state_) && !redocking_ && !test_ && !c.mower_enabled) {
    pause("MOWER_DISABLED", "Mowing was disabled while the job was active.");
  } else if (is_job_state(state_) && !redocking_ && (rain_hold_ || c.power_hold)) {
    auto_return_ = !test_;
    pause(rain_hold_ ? "RAIN_RETURN" : "CHARGE_OR_COOLING_RETURN",
          "The mowing job is paused and will wait for safe conditions.");
  } else if (const auto blade = state_ == State::Cutting && !waiting_for_result && !cut_result_observation_ ?
                       blade_running_issue() : std::string_view{};
             !blade.empty()) {
    pause("BLADE_CONFIRMATION_LOST", std::string(blade));
  } else if (state_ == State::Cutting && goal_ && goal_->accepted && !waiting_for_result &&
             current - last_tracking_feedback_ > 750ms) {
    pause("TRACKING_EVIDENCE_STALE", "Cutting stopped because path feedback was no longer fresh.");
  }

  if (state_ == State::Cutting && goal_ && goal_->owner == state_ && goal_->submit && !checkpoint_write_.valid() &&
      fix_lost_since_ == Clock::time_point{} && blade_running()) {
    auto submit = std::exchange(goal_->submit, {});
    submit();
  }
  if (state_ == State::Cutting && (goal_ || cut_result_observation_) && !tracking_observations_.empty()) {
    drain_tracking_observations();
    if (state_ == State::Cutting && cut_result_observation_ && tracking_observations_.empty()) {
      goal_finished(State::Cutting, true, false, {});
    }
  }
  finish_pending_skip(current);
  tick_schedule();
  if (state_ != State::Emergency && fix_lost_since_ == Clock::time_point{}) tick_run();
  publish_outline_approach();

  if (state_ == State::Recording && recording_ && !recording_pending_ && recording_->collecting &&
      recording_->automatic && recording_->type != "dock" && recording_->samples.size() < 5000 &&
      conditions().position_ready) {
    record_sample();
  }
  if (hardware_fresh()) {
    if (state_ == State::Ready && hardware_->dock_contact) {
      advance(Event::DockDetected, "DOCK_CONTACT", {});
    } else if (state_ == State::Docked) {
      if (hardware_->dock_contact) {
        dock_lost_since_ = {};
      } else {
        if (dock_lost_since_ == Clock::time_point{}) dock_lost_since_ = current;
        const auto ready = conditions();
        if (redock_armed_ && current - dock_lost_since_ < 500ms) {
          // A single missed contact sample does not authorize another maneuver.
        } else if (redock_armed_ && ready.emergency_clear && ready.drive_ready && ready.odometry_ready &&
                   ready.has_dock && ready.goal_idle && ready.storage_ok) {
          redocking_ = true;
          dock_retries_ = 0;
          advance(Event::Redock, "REDOCK_AUTHORIZED", "Qualified charging contact was lost.");
        } else {
          advance(Event::DockLost, "DOCK_CONTACT_LOST", {});
        }
      }
    }
  }
  publish_dock_reference();
  publish_outputs();
  publish_state();
}

void MissionNode::tick_schedule() {
  const auto c = conditions();
  if (auto_return_ && state_ == State::Paused && rejection(state_, Command::Dock, c).empty()) {
    auto_return_ = false;
    dock_retries_ = 0;
    dispatch_outcome(outcome(state_, Command::Dock, c), "RETURN_TO_DOCK");
  }

  const bool ready = state_ == State::Docked && c.dock_contact && hardware_->charging && hardware_->battery_full &&
                     !c.rain_hold && !c.power_hold;
  const bool awaiting_job = (c.has_job && resume_after_charge_) || (!c.has_job && auto_armed_);
  if (!ready || !awaiting_job) {
    readiness_since_ = {};
    return;
  }
  if (readiness_since_ == Clock::time_point{}) readiness_since_ = Clock::now();
  const auto command = c.has_job ? Command::Resume : Command::Start;
  if (Clock::now() - readiness_since_ >= seconds(battery_ready_seconds_) && rejection(state_, command, c).empty()) {
    start(command, "");
  }
}

void MissionNode::tick_run() {
  if (!storage_ok_ || !recovery_action_.empty() || cut_result_observation_) return;
  if (state_ == State::DockApproach && hold_for_contact()) return;
  if (goal_) return;
  if (is_navigation_state(state_) && state_ != State::Cutting && !blade_off_motion_ready()) {
    if (Clock::now() - entered_ > blade_rest_timeout()) {
      pause("BLADE_REST_UNCONFIRMED", "The blade has not been measured at rest for blade-off movement.");
    }
    return;
  }
  const auto c = conditions();
  if ((state_ == State::DockApproach || state_ == State::Undocking) &&
      (!c.odometry_ready || localization_->gnss_enabled || localization_received_ <= entered_)) {
    if (Clock::now() - entered_ > 3s) {
      pause("GNSS_GATE_UNCONFIRMED", "The estimator did not confirm the requested local-odometry mode.");
    }
    return;
  }
  const auto index = test_ ? test_segment_ : checkpoint_.segment;
  switch (state_) {
    case State::Undocking:
      if (Clock::now() - entered_ < seconds(undock_wait_seconds_)) break;
      if (!reverse_undock_ && (!perimeter_undock_ || redocking_)) {
        pause("UNDOCK_REVERSE_UNSUPPORTED", "This model configuration does not permit reversing.");
      } else if (!map_.dock() || !pose_ || !aligned(pose_->pose.pose, map_.dock()->station, endpoint_tolerance_)) {
        pause("UNDOCK_POSE_UNVERIFIED", "The robot pose is too far from the recorded charging pose.");
      } else {
        start_follow(undock_path(), dock_controller_, false);
      }
      break;
    case State::Acquire:
      if (c.position_ready && c.heading_ready && !c.dock_contact) {
        const auto current = Clock::now();
        if (acquisition_since_ == Clock::time_point{}) acquisition_since_ = current;
        if (current - acquisition_since_ >= seconds(gps_convergence_seconds_)) {
          advance(Event::PoseAcquired, "LOCALIZATION_ACQUIRED", {});
        }
      } else {
        acquisition_since_ = {};
      }
      if (state_ == State::Acquire && Clock::now() - entered_ > seconds(15. + gps_convergence_seconds_)) {
        pause("UNDOCK_LOCALIZATION_TIMEOUT", "No usable field pose was acquired after undocking.");
      }
      break;
    case State::Planning: request_plan(); break;
    case State::Transit: {
      if (index >= segments_.size()) throw std::logic_error("No segment for transit");
      const auto suffix = test_ ? 0 : checkpoint_.confirmed;
      if (align_outline_corner()) break;
      publish_outline_approach();
      if (outline_approach_active_ && !outline_approach_applied_) {
        if (Clock::now() - entered_ >= seconds(action_ready_timeout_)) {
          pause("OUTLINE_APPROACH_UNAVAILABLE", "The global costmap did not apply the outline entry obstacle.");
        }
        break;
      }
      start_navigation(segments_[index].path.poses.at(suffix).pose);
      break;
    }
    case State::RecoveryBackup:
    case State::RecoveryForward: start_recovery_motion(); break;
    case State::SpinUp:
      if (const auto fault = blade_spinup_fault(); !fault.empty()) {
        pause(std::string(fault), fault == "BLADE_DIRECTION_WAIT_TIMEOUT"
                                      ? "The hardware controller did not release its blade direction guard."
                                      : "The blade did not reach the configured measured RPM with fresh feedback.");
      } else if (blade_spinup_confirmed()) {
        advance(Event::BladeReady, "BLADE_CONFIRMED", {});
      }
      break;
    case State::Cutting:
    case State::Transfer:
    case State::NavigationTest: {
      if (index >= segments_.size()) throw std::logic_error("No segment to follow");
      auto path = segments_[index].path;
      start_follow(std::move(path), follow_controller_, state_ == State::Cutting);
      break;
    }
    case State::DockReacquire:
      if (c.position_ready && c.heading_ready) {
        advance(Event::PoseAcquired, "DOCK_RETRY_LOCALIZATION_READY", {});
      } else if (Clock::now() - entered_ > 15s) {
        pause("DOCK_RETRY_LOCALIZATION_TIMEOUT", "Wait for a usable pose and heading before retrying docking.");
      }
      break;
    case State::DockTransit:
      if (map_.dock())
        start_navigation(map_.dock()->approach);
      else
        pause("NO_DOCK", "A docking station is required.");
      break;
    case State::DockApproach:
      if (Clock::now() - entered_ >= seconds(dock_wait_seconds_)) {
        start_follow(dock_path(), dock_controller_, false);
      }
      break;
    case State::DockSettle:
      if (c.dock_contact && hardware_->charging) {
        if (!first_charge_stamp_) first_charge_stamp_ = rclcpp::Time(hardware_->header.stamp);
        if ((rclcpp::Time(hardware_->header.stamp) - *first_charge_stamp_).seconds() >= settle_seconds_) {
          redock_armed_ = redock_enabled_ && !redocking_;
          redocking_ = false;
          advance(Event::Settled, "DOCK_CHARGING_CONFIRMED", {});
        }
      } else {
        first_charge_stamp_.reset();
        if (Clock::now() - entered_ > seconds(settle_seconds_ + 8.0)) {
          dock_failed("Dock contact was not followed by sustained charging.");
        }
      }
      break;
    default: break;
  }
}

template <typename Action>
bool MissionNode::send(const typename rclcpp_action::Client<Action>::SharedPtr& client,
                       const typename Action::Goal& request, const std::string& action, double timeout) {
  if (goal_ || !recovery_action_.empty()) throw std::logic_error("Attempted to replace a live action goal");
  if (!client->action_server_is_ready() || (!std::is_same_v<Action, Coverage> && !navigation_ready())) {
    const auto current = Clock::now();
    if (action_wait_since_ == Clock::time_point{}) action_wait_since_ = current;
    if (current - action_wait_since_ > seconds(action_ready_timeout_)) {
      pause("ACTION_SERVER_UNAVAILABLE", action + " did not become ready before the deadline.");
    }
    return false;
  }
  action_wait_since_ = {};
  const auto token = ++goal_token_;
  const auto owner = state_;
  goal_.emplace();
  goal_->token = token;
  goal_->owner = owner;
  if (action == perimeter_action_) goal_->source = VelocitySource::Perimeter;
  if constexpr (std::is_same_v<Action, BackUp> || std::is_same_v<Action, DriveOnHeading> ||
                std::is_same_v<Action, Spin>) {
    goal_->source = VelocitySource::Recovery;
  }
  goal_->alignment = std::is_same_v<Action, Spin>;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  typename rclcpp_action::Client<Action>::SendGoalOptions callbacks;
  const auto on_result = [this, token](const typename Handle::WrappedResult& result) {
    if (!goal_ || goal_->token != token) return;
    // A nonterminal result cannot release the recorded owner.
    if (!terminal_status(static_cast<std::int8_t>(result.code))) {
      begin_recovery();
      if (state_ != State::Emergency)
        pause("ACTION_TERMINAL_UNKNOWN", "The server could not confirm the action's terminal state.");
      return;
    }
    const auto owner = goal_->owner;
    const auto cancelled = goal_->cancelling;
    const auto contact = goal_->reached_contact;
    const auto retry_on_timeout = goal_->retry_on_timeout;
    const bool blade_confirmed = owner == State::Cutting && blade_running();
    publish_outputs(true);
    goal_.reset();
    nav_velocity_.reset();
    checkpoint_.pending_action.clear();
    if (!persist()) {
      pause("CHECKPOINT_UNAVAILABLE", "Could not record the terminal action.");
      return;
    }
    if (owner != state_ || fix_lost_since_ != Clock::time_point{}) return;
    if (retry_on_timeout && cancelled) {
      retry_approach("The previous approach reached a terminal state after its deadline.");
      return;
    }
    if (cancelled && !contact) return;
    const bool success = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result;
    try {
      if constexpr (std::is_same_v<Action, Coverage>) {
        if (success && result.result->success)
          accept_plan(*result.result);
        else
          pause("COVERAGE_PLAN_FAILED", result.result ? result.result->reason : "The coverage provider failed.");
      } else {
        if constexpr (std::is_same_v<Action, Navigate>) {
          if (owner == State::Transit && result.code == rclcpp_action::ResultCode::ABORTED) {
            retry_approach(result.result ? result.result->error_msg : "The approach was aborted.");
            return;
          }
        }
        goal_finished(owner, success && result.result->error_code == 0, contact,
                      result.result ? result.result->error_msg : "The navigation server failed.", blade_confirmed);
      }
    } catch (const std::exception& error) {
      pause("ACTION_RESULT_INVALID", error.what());
    }
  };
  callbacks.result_callback = on_result;
  callbacks.goal_response_callback = [this, token, client, action, on_result](typename Handle::SharedPtr handle) {
    if (!goal_ || goal_->token != token) return;
    if (!handle) {
      const auto owner = goal_->owner;
      const auto cancelling = goal_->cancelling;
      goal_.reset();
      checkpoint_.pending_action.clear();
      if (!persist()) {
        pause("CHECKPOINT_UNAVAILABLE", "Could not record action rejection.");
      } else if (!cancelling && owner == state_) {
        goal_finished(owner, false, false, "The action server rejected the goal.");
      }
      return;
    }
    goal_->accepted = true;
    goal_->cancel = [this, client, handle] {
      try {
        client->async_cancel_goal(handle);
      } catch (const std::exception& error) {
        RCLCPP_WARN(get_logger(), "Cancel request failed while awaiting action result: %s", error.what());
      }
    };
    if (checkpoint_.pending_action != action + ":" + uuid_text(handle->get_goal_id())) {
      pause("ACTION_OWNER_MISMATCH", "The action response does not belong to the recorded goal.");
      return;
    }
    goal_->terminal = [handle] { return terminal_status(handle->get_status()); };
    goal_->stop_callbacks = [client, handle] { client->stop_callbacks(handle); };
    goal_->retry_result = [this, token, action, id = handle->get_goal_id(), on_result] {
      // The action client deduplicates async_get_result(). Use an independent
      // read-only request whose lifetime is scoped to the current goal.
      using ResultService = typename Action::Impl::GetResultService;
      try {
        if (!goal_->result_reader) goal_->result_reader = create_client<ResultService>(action + "/_action/get_result");
        const auto reader = std::static_pointer_cast<rclcpp::Client<ResultService>>(goal_->result_reader);
        if (!reader->service_is_ready()) return false;
        auto request = std::make_shared<typename ResultService::Request>();
        request->goal_id.uuid = id;
        reader->async_send_request(
            request, [this, token, id, on_result](typename rclcpp::Client<ResultService>::SharedFuture future) {
              if (!goal_ || goal_->token != token) return;
              const auto response = future.get();
              if (!terminal_status(response->status)) return;
              typename Handle::WrappedResult result;
              result.goal_id = id;
              result.code = static_cast<rclcpp_action::ResultCode>(response->status);
              result.result = std::make_shared<typename Action::Result>(response->result);
              goal_->stop_callbacks();
              on_result(result);
            });
      } catch (const std::exception& error) {
        RCLCPP_WARN(get_logger(), "Could not read the recorded action result: %s", error.what());
      }
      return true;
    };
    if (goal_->cancelling || goal_->owner != state_) {
      goal_->cancel();
    } else {
      nav_armed_after_ = now();
      nav_velocity_.reset();
      last_tracking_feedback_ = Clock::now();
      last_controller_index_ = 0;
      if (state_ == State::Cutting && progress_ && pose_) {
        // Refresh the initial observation after action acceptance. No pose
        // sampled while waiting for acceptance is credited to the path.
        try {
          const auto& segment = segments_.at(checkpoint_.segment);
          std::vector<Point> samples;
          for (const auto& pose : segment.path.poses) samples.push_back(point(pose.pose));
          progress_.emplace(std::move(samples), checkpoint_.confirmed, pose_observation(0), corridor_,
                            endpoint_tolerance_, max_cut_speed_);
        } catch (const std::exception& error) {
          pause("TRACKING_START_UNVERIFIED", error.what());
        }
      }
    }
  };
  if constexpr (std::is_same_v<Action, Follow>) {
    callbacks.feedback_callback = [this, token](typename Handle::SharedPtr,
                                                std::shared_ptr<const Follow::Feedback> feedback) {
      if (goal_ && goal_->token == token && goal_->accepted && !goal_->cancelling && goal_->owner == state_ &&
          state_ == State::Cutting) {
        verify_progress(*feedback);
      }
    };
  }
  auto submit = [this, client, request, callbacks = std::move(callbacks), timeout] {
    goal_->deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(seconds(timeout));
    try {
      client->async_send_goal(request, callbacks);
    } catch (const std::exception& error) {
      // The transport can fail after submitting a request. Recover by its
      // recorded UUID, following the same path as a restarted process.
      if (!begin_recovery()) goal_.reset();
      pause("ACTION_SEND_FAILED", error.what());
      return false;
    }
    return true;
  };
  if constexpr (std::is_same_v<Action, Follow>) {
    if (owner == State::Cutting) {
      // Keep qualifying blade power while the exact goal UUID is written.
      // Drive remains disabled until that durable goal is accepted.
      checkpoint_.pending_action = action + ":" + uuid_text(follow_client_->reserve_goal_id());
      if (!persist_async()) {
        checkpoint_.pending_action.clear();
        follow_client_->discard_reserved_goal();
        goal_.reset();
        pause("CHECKPOINT_UNAVAILABLE", "Could not record ownership of the cutting action.");
        return false;
      }
      goal_->deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(seconds(action_ready_timeout_));
      goal_->submit = std::move(submit);
      return true;
    }
  }
  return submit();
}

bool MissionNode::await_terminal_result(Clock::time_point current) {
  if (goal_->terminal_since == Clock::time_point{}) {
    if (!goal_->terminal || !goal_->terminal()) return false;
    goal_->terminal_since = current;
  }
  const auto elapsed = current - goal_->terminal_since;
  if (elapsed >= kResultTimeout) {
    goal_->stop_callbacks();
    goal_.reset();
    auto completed = std::exchange(checkpoint_.pending_action, {});
    if (state_ == State::Emergency) {
      persist();
    } else {
      auto_armed_ = auto_return_ = resume_after_charge_ = false;
      readiness_since_ = {};
      pause("ACTION_RESULT_UNAVAILABLE",
            "The recorded goal ended without a result. Issue a separate command to resume.");
    }
    if (!storage_ok_) checkpoint_.pending_action = std::move(completed);
  } else if (elapsed >= kResultRetryDelay) {
    // Drive stops on terminal status. Give the usual result callback a short
    // window to use the current blade evidence before revoking blade power too.
    goal_->result_overdue = true;
    if (goal_->retry_result && goal_->retry_result()) goal_->retry_result = {};
  }
  return true;
}

void MissionNode::cancel_goal(bool reached_contact) {
  tracking_observations_.clear();
  cut_result_observation_.reset();
  if (!goal_ || goal_->cancelling) return;
  publish_outputs(true);
  if (goal_->submit) {
    follow_client_->discard_reserved_goal();
    goal_.reset();
    checkpoint_.pending_action.clear();
    persist();
    return;
  }
  goal_->cancelling = true;
  goal_->reached_contact = reached_contact;
  goal_->cancel_deadline = Clock::now() + 3s;
  if (goal_->cancel) goal_->cancel();
}

bool MissionNode::begin_recovery() {
  if (checkpoint_.pending_action.empty()) return false;
  publish_outputs(true);
  recovery_action_ = checkpoint_.pending_action;
  recovery_client_.reset();
  recovery_sub_.reset();
  recovery_last_cancel_ = {};
  recovery_cancel_request_.reset();
  recovery_attempts_ = 0;
  recovery_status_ = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
  goal_.reset();
  nav_velocity_.reset();
  return true;
}

void MissionNode::recover_goal() {
  const auto separator = recovery_action_.rfind(':');
  if (separator == std::string::npos) return;
  const auto action = recovery_action_.substr(0, separator);
  if (action != coverage_action_ && action != follow_action_ && action != navigate_action_ &&
      action != perimeter_action_ && action != backup_action_ && action != forward_action_ && action != spin_action_)
    return;
  const auto uuid = std::string_view(recovery_action_).substr(separator + 1);
  // A zero UUID would address every goal. An invalid goal journal requires
  // the stopped-server reset procedure.
  const auto hex_offset = [](char digit) { return std::string_view("0123456789abcdef").find(digit); };
  if (uuid.size() != 32 || uuid.find_first_not_of('0') == std::string_view::npos ||
      !std::ranges::all_of(uuid, [&](char digit) { return hex_offset(digit) != std::string_view::npos; }))
    return;

  if (!recovery_sub_) {
    recovery_sub_ = create_subscription<GoalStatus>(
        action + "/_action/status", rclcpp::QoS(1).reliable().transient_local(),
        [this, pending = recovery_action_](GoalStatus::ConstSharedPtr status) {
          if (recovery_action_ == pending) check_recovery_status(*status);
        });
    recovery_client_ = create_client<Cancel>(action + "/_action/cancel_goal");
  }
  const auto current = Clock::now();
  if (recovery_cancel_request_ && current - recovery_last_cancel_ >= kRecoveryReplyTimeout) {
    recovery_client_->remove_pending_request(*recovery_cancel_request_);
    recovery_cancel_request_.reset();
  }
  const auto interval = recovery_attempts_ < kFastRecoveryAttempts ? kRecoveryCancelInterval : kRecoverySlowInterval;
  if (recovery_cancel_request_ || recovery_attempts_ >= kRecoveryAttempts ||
      current - recovery_last_cancel_ < interval || !recovery_client_->service_is_ready())
    return;

  auto request = std::make_shared<Cancel::Request>();
  for (std::size_t i = 0; i < request->goal_info.goal_id.uuid.size(); ++i) {
    request->goal_info.goal_id.uuid[i] =
        static_cast<std::uint8_t>(hex_offset(uuid[2 * i]) * 16 + hex_offset(uuid[2 * i + 1]));
  }
  recovery_last_cancel_ = current;
  ++recovery_attempts_;
  auto sent = recovery_client_->async_send_request(
      request, [this, pending = recovery_action_](rclcpp::Client<Cancel>::SharedFuture) {
        if (recovery_action_ != pending) return;
        recovery_cancel_request_.reset();
        // ROS also returns ERROR_GOAL_TERMINATED for a goal still in CANCELING.
        // Keep ownership until the status stream proves this UUID is terminal.
      });
  recovery_cancel_request_ = sent.request_id;
}

void MissionNode::check_recovery_status(const GoalStatus& status) {
  if (recovery_action_.empty()) return;
  const auto expected = std::string_view(recovery_action_).substr(recovery_action_.rfind(':') + 1);
  for (const auto& entry : status.status_list) {
    if (uuid_text(entry.goal_info.goal_id.uuid) != expected) continue;
    using Status = action_msgs::msg::GoalStatus;
    if (terminal_status(entry.status)) {
      finish_recovery();
      return;
    }
    if ((entry.status == Status::STATUS_ACCEPTED || entry.status == Status::STATUS_EXECUTING) &&
        entry.status > recovery_status_) {
      // A late acceptance may appear after the initial retry window. A new
      // phase for this exact UUID earns another bounded window.
      recovery_status_ = entry.status;
      recovery_attempts_ = 0;
    }
  }
}

void MissionNode::finish_recovery() {
  if (recovery_cancel_request_) {
    recovery_client_->remove_pending_request(*recovery_cancel_request_);
    recovery_cancel_request_.reset();
  }
  checkpoint_.pending_action.clear();
  if (!persist()) {
    checkpoint_.pending_action = recovery_action_;
    return;
  }
  recovery_action_.clear();
  recovery_client_.reset();
  recovery_sub_.reset();
  if (state_ != State::Emergency)
    transition_to(state_, "PREVIOUS_ACTION_IDLE", "The previous goal reached a terminal state.");
  else
    publish_state(false);
}

bool MissionNode::wait_for_global_fix() {
  const auto current = Clock::now();
  const auto c = conditions();
  if (c.position_ready && c.heading_ready) {
    if (fix_lost_since_ == Clock::time_point{}) return false;
    if (goal_ || !recovery_action_.empty()) return true;
    if (current - fix_lost_since_ >= seconds(gps_timeout_)) {
      pause("GPS_TIMEOUT", "Localization did not recover within the configured time.");
      return true;
    }
    fix_lost_since_ = {};
    if (is_recovery_state(state_)) {
      pause("RECOVERY_LOCALIZATION_LOST", "The recovery manoeuvre was interrupted.");
    } else {
      const auto outcome_name = outcome(state_, Event::FixRecovered, c);
      const auto& edges = graph_->machine()->get_transitions().at(graph_state_id_);
      if (!outcome_name.empty() && !edges.contains(std::string(outcome_name))) {
        pause("LOCALIZATION_RESUME_REQUIRED", "Localization qualified again. Resume the last confirmed sample.");
      } else {
        dispatch_outcome(outcome_name, "LOCALIZATION_REACQUIRED", "Restarting at the last confirmed sample.");
      }
    }
    return true;
  }

  // The grace period only preserves the current operation while stopped.
  // Stale poses, odometry or status still revoke authority immediately.
  if (!c.odometry_ready || gps_timeout_ == 0.0) {
    pause("LOCALIZATION_NOT_READY", "The map pose or heading is stale or unavailable.");
    return true;
  }
  if (fix_lost_since_ == Clock::time_point{}) {
    fix_lost_since_ = current;
    cancel_goal();
    transition_to(state_, "LOCALIZATION_HOLD", "Waiting for a fresh qualified position and heading while stopped.");
  } else if (current - fix_lost_since_ >= seconds(gps_timeout_)) {
    pause("GPS_TIMEOUT", "Localization did not recover within the configured time.");
  }
  return true;
}

bool MissionNode::hold_for_contact() {
  if (!hardware_fresh() || !hardware_->dock_contact) {
    dock_contact_since_ = {};
    return false;
  }
  if (!goal_) {
    advance(Event::Contact, "DOCK_CONTACT", {});
  } else if (!goal_->cancelling) {
    const auto current = Clock::now();
    if (dock_contact_since_ == Clock::time_point{}) dock_contact_since_ = current;
    // Keep only the already-owned, collision-checked ingress running. The
    // perimeter supplier stops at contact independently using its own feedback.
    if (goal_->source != VelocitySource::Navigation || !fresh(hardware_->header.stamp, hardware_received_, 0.5) ||
        current - dock_contact_since_ >= seconds(docking_extra_time_)) {
      cancel_goal(true);
    }
  }
  return true;
}

void MissionNode::retry_approach(const std::string& detail) {
  const auto c = conditions();
  if (++approach_attempts_ >= max_first_point_attempts_ ||
      !graph_->machine()->get_transitions().at(graph_state_id_).contains("recover_approach") || !c.position_ready ||
      !c.heading_ready || !c.odometry_ready || !c.navigation_ready || !c.hardware_fresh || !c.emergency_clear ||
      !c.drive_ready || c.dock_contact || c.rain_hold || c.power_hold || (!test_ && c.manual_pause)) {
    pause("SEGMENT_APPROACH_FAILED", detail.empty() ? "The confirmed segment start could not be reached." : detail);
    return;
  }
  advance(Event::RecoverApproach, "APPROACH_RECOVERY", detail);
}

void MissionNode::start_recovery_motion() {
  const auto c = conditions();
  if (c.dock_contact || !c.odometry_ready) {
    pause("RECOVERY_INTERLOCK", "Recovery requires a clear station and fresh odometry.");
    return;
  }
  if (!blade_stopped() && (!test_ || c.blade_feedback)) {
    if (Clock::now() - entered_ >= seconds(spinup_seconds_)) {
      pause("RECOVERY_BLADE_NOT_STOPPED", "Wait for valid stopped-blade feedback before manoeuvring.");
    }
    return;
  }
  if (state_ == State::RecoveryBackup && !reverse_undock_) {
    advance(Event::RecoveryTryForward, "RECOVERY_FORWARD_ONLY", {});
    return;
  }
  recovery_start_ = pose_->pose.pose;
  if (state_ == State::RecoveryBackup) {
    BackUp::Goal request;
    request.target.x = -kRecoveryDistance;
    request.speed = kRecoverySpeed;
    request.time_allowance.sec = 5;
    request.disable_collision_checks = false;
    send<BackUp>(backup_client_, request, backup_action_, 6);
  } else {
    DriveOnHeading::Goal request;
    request.target.x = kRecoveryDistance;
    request.speed = kRecoverySpeed;
    request.time_allowance.sec = 5;
    request.disable_collision_checks = false;
    send<DriveOnHeading>(forward_client_, request, forward_action_, 6);
  }
}

void MissionNode::publish_outline_approach() {
  const auto index = test_ ? test_segment_ : checkpoint_.segment;
  const auto suffix = test_ ? 0 : checkpoint_.confirmed;
  const bool active = add_fake_obstacle_ && state_ == State::Transit && !is_outline_corner() &&
                      fix_lost_since_ == Clock::time_point{} &&
                      (!goal_ || (outline_approach_active_ && !goal_->cancelling)) && index < segments_.size() &&
                      segments_[index].outline_classification == Segment::OUTLINE &&
                      suffix < segments_[index].path.poses.size();
  const auto current = Clock::now();
  if (!active && !outline_approach_active_) return;
  if (active && outline_approach_active_ && current - last_outline_approach_ < 100ms) return;
  geometry_msgs::msg::PoseStamped approach;
  approach.header.stamp = now();
  if (active) {
    if (!outline_approach_active_) {
      outline_requested_after_ = rclcpp::Time(approach.header.stamp);
      outline_approach_applied_ = false;
    }
    approach.header.frame_id = "map";
    approach.pose = segments_[index].path.poses[suffix].pose;
  } else {
    outline_requested_after_.reset();
    outline_approach_applied_ = false;
  }
  outline_approach_pub_->publish(approach);
  last_outline_approach_ = current;
  outline_approach_active_ = active;
}

bool MissionNode::is_outline_corner() const {
  const auto index = test_ ? test_segment_ : checkpoint_.segment;
  if (!coverage_settings_.allow_pivot || index == 0 || index >= segments_.size() ||
      (!test_ && checkpoint_.confirmed != 0)) {
    return false;
  }
  const auto& previous = segments_[index - 1];
  const auto& current = segments_[index];
  return previous.outline_classification == Segment::OUTLINE && current.outline_classification == Segment::OUTLINE &&
         distance(point(previous.path.poses.back().pose), point(current.path.poses.front().pose)) < 1e-5;
}

bool MissionNode::align_outline_corner() {
  if (!is_outline_corner()) return false;
  const auto index = test_ ? test_segment_ : checkpoint_.segment;
  const auto& start = segments_[index].path.poses.front().pose;
  if (!pose_fresh() || distance(point(pose_->pose.pose), point(start)) > 0.045) return false;
  const auto c = conditions();
  if (!c.odometry_ready || c.dock_contact) {
    pause("OUTLINE_ALIGNMENT_INTERLOCK", "Aligning at an outline corner requires fresh odometry off the dock.");
    return true;
  }
  if (!blade_stopped() && (!test_ || c.blade_feedback)) {
    if (Clock::now() - entered_ >= seconds(spinup_seconds_)) {
      pause("ALIGNMENT_BLADE_NOT_STOPPED", "The blade did not stop for outline alignment.");
    }
    return true;
  }
  const auto angle = std::remainder(yaw(start) - yaw(pose_->pose.pose), 2. * std::numbers::pi);
  if (std::abs(angle) < 0.18) {
    advance(Event::AtSegment, "AT_SEGMENT_START", {});
    return true;
  }
  Spin::Goal request;
  request.target_yaw = static_cast<float>(angle);
  request.time_allowance.sec = 18;
  request.disable_collision_checks = false;
  send<Spin>(spin_client_, request, spin_action_, 20);
  return true;
}

bool MissionNode::segment_start_aligned() const {
  const auto index = test_ ? test_segment_ : checkpoint_.segment;
  const auto suffix = test_ ? 0 : checkpoint_.confirmed;
  return pose_fresh() && index < segments_.size() && suffix < segments_[index].path.poses.size() &&
         aligned(pose_->pose.pose, segments_[index].path.poses[suffix].pose, endpoint_tolerance_);
}

void MissionNode::start_navigation(const geometry_msgs::msg::Pose& pose) {
  Navigate::Goal request;
  request.pose.header.stamp = now();
  request.pose.header.frame_id = "map";
  request.pose.pose = pose;
  send<Navigate>(navigate_client_, request, navigate_action_, 240);
}

void MissionNode::start_follow(nav_msgs::msg::Path path, const std::string& controller, bool verify_cut) {
  if (verify_cut) {
    if (!pose_fresh() || !blade_running())
      throw std::runtime_error("Fresh pose and measured blade motion are required.");
    std::vector<Point> points;
    for (const auto& pose : path.poses) points.push_back(point(pose.pose));
    progress_.emplace(std::move(points), checkpoint_.confirmed, pose_observation(0), corridor_, endpoint_tolerance_,
                      max_cut_speed_);
  }
  if (is_job_state(state_) && !test_ && state_ != State::Undocking) {
    path.poses.erase(path.poses.begin(), path.poses.begin() + static_cast<std::ptrdiff_t>(checkpoint_.confirmed));
  }
  if (path.poses.size() < 2) throw std::runtime_error("The requested segment does not have a usable suffix.");
  const bool dock = state_ == State::DockApproach || state_ == State::Undocking;
  Follow::Goal request;
  path.header.frame_id = "map";
  path.header.stamp = now();
  for (auto& pose : path.poses) pose.header = path.header;
  request.path = std::move(path);
  const bool perimeter = perimeter_signal_ != 0 && (state_ == State::DockApproach ||
                                                    (state_ == State::Undocking && perimeter_undock_ && !redocking_));
  if (perimeter) {
    const auto mode = state_ == State::Undocking ? "perimeter_undock:" : "perimeter_dock:";
    request.controller_id = mode + std::to_string(perimeter_signal_);
    send<Follow>(perimeter_client_, request, perimeter_action_, 240);
    return;
  }
  request.controller_id = controller;
  request.path_handler_id = path_handler_;
  request.goal_checker_id = verify_cut ? cut_goal_checker_ : goal_checker_;
  request.progress_checker_id = progress_checker_;
  send<Follow>(follow_client_, request, follow_action_, dock ? 45 : 600);
}

nav_msgs::msg::Path MissionNode::dock_path() const {
  if (!map_.dock()) throw std::logic_error("No docking station configured");
  const auto& dock = *map_.dock();
  const auto& start = dock.approach;
  if (distance(point(start), point(dock.station)) > 8.0)
    throw std::invalid_argument("Dock ingress is longer than eight metres.");
  // The recorded station is the nominal contact pose. The controller may
  // finish within its goal tolerance before the physical switch closes.
  // Continue along the dock axis within the configured contact search limit.
  auto end = dock.station;
  end.position.x += dock_contact_search_distance_ * std::cos(yaw(dock.station));
  end.position.y += dock_contact_search_distance_ * std::sin(yaw(dock.station));
  const auto length = distance(point(start), point(end));
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  const auto steps = static_cast<std::size_t>(std::ceil(length / 0.1));
  for (std::size_t i = 0; i <= steps; ++i) {
    geometry_msgs::msg::PoseStamped stamped;
    stamped.pose = start;
    const double ratio = static_cast<double>(i) / static_cast<double>(steps);
    stamped.pose.position.x += ratio * (end.position.x - start.position.x);
    stamped.pose.position.y += ratio * (end.position.y - start.position.y);
    path.poses.push_back(stamped);
  }
  return path;
}

nav_msgs::msg::Path MissionNode::undock_path() {
  const auto& dock = map_.dock().value();
  const auto& actual = pose_->pose.pose;
  const auto approach_distance = distance(point(dock.station), point(dock.approach));
  const auto distance = redocking_ || undock_distance_ < 0 ? approach_distance : undock_distance_;
  const bool perimeter_exit = perimeter_undock_ && !redocking_;
  if (perimeter_exit && (distance <= 0.5 || distance > 8.0)) {
    throw std::invalid_argument("Perimeter exit distance must be in (0.5, 8] metres.");
  }
  double angle = undock_angle_;
  if (!fixed_undock_angle_ && !redocking_ && !perimeter_exit) {
    static std::mt19937 generator(std::random_device{}());
    angle = std::uniform_real_distribution<double>(-std::abs(angle), std::abs(angle))(generator);
  }
  const auto angled_distance = redocking_ || perimeter_exit ? 0. : undock_angled_distance_;
  const auto samples =
      undock_trajectory({point(actual), yaw(actual)}, distance, angled_distance, angle, curved_undock_);
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (const auto& sample : samples) {
    geometry_msgs::msg::PoseStamped stamped;
    stamped.pose = actual;
    stamped.pose.position.x = sample.position.x;
    stamped.pose.position.y = sample.position.y;
    set_yaw(stamped.pose, sample.heading);
    path.poses.push_back(stamped);
  }
  undock_start_ = path.poses.front().pose;
  undock_end_ = path.poses.back().pose;
  return path;
}

void MissionNode::goal_finished(State owner, bool success, bool reached_contact, const std::string& detail,
                               bool blade_confirmed) {
  if (owner == State::DockApproach) {
    if ((success || reached_contact) && hardware_fresh() && hardware_->dock_contact) {
      advance(Event::Contact, "DOCK_CONTACT", {});
    } else {
      dock_failed(detail.empty() ? "The approach ended without verified dock contact." : detail);
    }
    return;
  }
  if (is_recovery_state(owner)) {
    const auto c = conditions();
    if (success && c.position_ready && c.heading_ready && c.odometry_ready && recovery_start_) {
      const auto& start = *recovery_start_;
      const auto& end = pose_->pose.pose;
      const auto along = (end.position.x - start.position.x) * std::cos(yaw(start)) +
                         (end.position.y - start.position.y) * std::sin(yaw(start));
      const auto sign = owner == State::RecoveryBackup ? -1.0 : 1.0;
      if (along * sign >= kRecoveryDistance - 0.05 && along * sign <= kRecoveryDistance + 0.12) {
        advance(Event::RetryApproach, "RECOVERY_APPROACH_RETRY", "Retrying the same confirmed segment start.");
        return;
      }
    }
    if (owner == State::RecoveryBackup && !success && c.position_ready && c.heading_ready && c.odometry_ready) {
      advance(Event::RecoveryTryForward, "RECOVERY_FORWARD_ATTEMPT", detail);
    } else {
      pause("RECOVERY_MOTION_FAILED", detail.empty() ? "Recovery displacement could not be verified." : detail);
    }
    return;
  }
  if (!success || !pose_fresh()) {
    if (owner == State::DockTransit)
      dock_failed(detail);
    else
      pause("NAVIGATION_FAILED", detail.empty() ? "Navigation did not finish with a fresh pose." : detail);
    return;
  }
  if (needs_global_fix(owner) && wait_for_global_fix()) return;
  const auto index = test_ ? test_segment_ : checkpoint_.segment;
  switch (owner) {
    case State::Undocking: {
      const bool ended = conditions().odometry_ready && hardware_fresh() && !hardware_->dock_contact && undock_start_ &&
                         undock_end_ &&
                         (perimeter_undock_ && !redocking_
                              ? distance(point(pose_->pose.pose), point(*undock_start_)) >=
                                    distance(point(*undock_end_), point(*undock_start_)) - endpoint_tolerance_
                              : aligned(pose_->pose.pose, *undock_end_, endpoint_tolerance_));
      if (ended) {
        advance(Event::Undocked, "UNDOCKED", {});
      } else {
        pause("UNDOCK_ENDPOINT_UNVERIFIED", "A fresh pose did not confirm the intended dock exit.");
      }
      break;
    }
    case State::DockTransit:
      if (!map_.dock() || !aligned(pose_->pose.pose, map_.dock()->approach, endpoint_tolerance_)) {
        dock_failed("The approach pose or alignment was not independently confirmed.");
      } else {
        advance(Event::DockAligned, "DOCK_ALIGNED", {});
      }
      break;
    case State::Transit:
      if (!segment_start_aligned()) {
        retry_approach("The mower did not reach the planned segment start pose.");
      } else {
        advance(Event::AtSegment, "AT_SEGMENT_START", {});
      }
      break;
    case State::Cutting:
    case State::Transfer:
    case State::NavigationTest: {
      if (owner == State::Cutting && !tracking_observations_.empty() && blade_confirmed) {
        // The terminal result already revoked drive and blade permissions.
        // Old controller evidence may finish resolving against the pose and
        // blade observations captured before the result.
        cut_result_observation_ = pose_observation(0);
        return;
      }
      const auto terminal = std::exchange(cut_result_observation_, {});
      blade_confirmed = terminal || blade_confirmed;
      if (owner == State::Cutting && progress_ && blade_confirmed && tracking_observations_.empty() &&
          Clock::now() - last_tracking_feedback_ < 750ms) {
        auto final_pose = terminal.value_or(pose_observation(0));
        final_pose.controller_index = last_controller_index_;
        if (!progress_->observe(final_pose)) {
          pause("SEGMENT_ENDPOINT_UNVERIFIED", tracking_detail(progress_->failure()));
          return;
        }
      }
      if (!aligned(pose_->pose.pose, segments_.at(index).path.poses.back().pose, endpoint_tolerance_) ||
          (owner == State::Cutting &&
           (!progress_ || !progress_->complete() || !blade_confirmed || !tracking_observations_.empty()))) {
        pause("SEGMENT_ENDPOINT_UNVERIFIED",
              owner == State::Cutting
                  ? tracking_detail("The action result lacked independent evidence for the endpoint.")
                  : "The action result lacked independent evidence for the endpoint.");
      } else {
        finish_segment();
      }
      break;
    }
    default: break;
  }
}

void MissionNode::dock_failed(const std::string& detail) {
  if (dock_retries_++ < dock_retry_limit_ && pose_fresh() && !conditions().dock_contact) {
    advance(Event::RetryDock, "DOCK_RETRY", detail);
  } else {
    pause("DOCK_FAILED", detail.empty() ? "Inspect the approach and charger contact." : detail);
  }
}

std::string MissionNode::tracking_detail(std::string_view reason) const {
  const auto& segment = segments_.at(checkpoint_.segment);
  const auto confirmed = progress_ ? progress_->confirmed() : checkpoint_.confirmed;
  const auto sample = std::min(confirmed + 1, segment.path.poses.size() - 1);
  const auto target = point(segment.path.poses[sample].pose);
  std::ostringstream result;
  result << reason << " Segment " << checkpoint_.segment << ", confirmed sample " << confirmed << ", next sample "
         << sample << " (" << target.x << ", " << target.y << ')';
  if (pose_) {
    const auto actual = point(pose_->pose.pose);
    result << ", observed (" << actual.x << ", " << actual.y << ')';
  }
  result << ", controller suffix index " << last_controller_index_ << '.';
  return result.str();
}

Observation MissionNode::pose_observation(std::size_t controller_index) const {
  return {point(pose_->pose.pose), std::chrono::nanoseconds(rclcpp::Time(pose_->header.stamp).nanoseconds()),
          controller_index};
}

void MissionNode::verify_progress(const Follow::Feedback& feedback) {
  const auto& tracking = feedback.tracking_feedback;
  const auto received = Clock::now();
  const auto c = conditions();
  if (!c.position_ready || !c.heading_ready) {
    wait_for_global_fix();
    return;
  }
  if (const auto blade = blade_running_issue(); !blade.empty()) {
    pause("BLADE_CONFIRMATION_LOST", tracking_detail(blade));
    return;
  }
  std::string_view invalid;
  if (!progress_) {
    invalid = "The active cut has no verified progress state.";
  } else if (!fresh(tracking.header.stamp, received, 0.5)) {
    invalid = "The controller tracking feedback timestamp was stale or invalid.";
  } else if (!fresh(tracking.robot_pose.header.stamp, received, 0.5)) {
    invalid = "The controller pose timestamp was stale or invalid.";
  } else if (tracking.robot_pose.header.frame_id.empty()) {
    invalid = "The controller pose did not identify its coordinate frame.";
  } else if (!std::isfinite(tracking.position_tracking_error)) {
    invalid = "The controller did not report a finite tracking error.";
  } else if (std::abs(tracking.position_tracking_error) > corridor_) {
    invalid = "The controller tracking error exceeded the configured corridor.";
  }
  if (!invalid.empty()) {
    pause("TRACKING_EVIDENCE_INVALID", tracking_detail(invalid));
    return;
  }
  if (tracking_observations_.size() == kMaxPendingTrackingObservations) {
    pause("TRACKING_FRAME_UNAVAILABLE", tracking_detail("Controller feedback accumulated without its map transform."));
    return;
  }
  tracking_observations_.push_back(
      {tracking.robot_pose, tracking.header.stamp, pose_observation(tracking.current_path_index), received});
  drain_tracking_observations();
}

void MissionNode::drain_tracking_observations() {
  while (!tracking_observations_.empty()) {
    const auto& sample = tracking_observations_.front();
    if (Clock::now() - sample.received >= kTrackingTransformWait) {
      pause("TRACKING_FRAME_UNAVAILABLE",
            tracking_detail("The original controller pose transform missed its deadline."));
      return;
    }
    auto robot_pose = sample.controller_pose;
    try {
      if (robot_pose.header.frame_id != "map") {
        try {
          robot_pose = tf_buffer_->transform(robot_pose, "map");
        } catch (const tf2::ExtrapolationException&) {
          const auto latest = tf_buffer_->lookupTransform("map", robot_pose.header.frame_id, tf2::TimePointZero);
          const auto skew = rclcpp::Time(robot_pose.header.stamp) - rclcpp::Time(latest.header.stamp);
          if (std::abs(skew.seconds()) > 0.1) throw;
          tf2::doTransform(sample.controller_pose, robot_pose, latest);
        }
      }
    } catch (const tf2::TransformException&) {
      // Later samples cannot bypass a controller pose whose transform is late.
      return;
    }
    std::string_view invalid;
    if (!fresh(sample.tracking_stamp, sample.received, 0.5)) {
      invalid = "The controller tracking feedback expired while waiting for the map transform.";
    } else if (!fresh(sample.controller_pose.header.stamp, sample.received, 0.5)) {
      invalid = "The controller pose expired while waiting for the map transform.";
    } else if (!(distance(point(robot_pose.pose), sample.independent.position) <= corridor_)) {
      invalid = "The transformed controller pose disagreed with the measured map pose.";
    }
    if (!invalid.empty()) {
      pause("TRACKING_EVIDENCE_INVALID", tracking_detail(invalid));
      return;
    }
    last_tracking_feedback_ = sample.received;
    last_controller_index_ = sample.independent.controller_index;
    if (!progress_->observe(sample.independent)) {
      pause("TRACKING_CONTINUITY_LOST", tracking_detail(progress_->failure()));
      return;
    }
    tracking_observations_.pop_front();

    const auto& segment = segments_.at(checkpoint_.segment);
    const auto safe_suffix = std::min(progress_->confirmed(), segment.path.poses.size() - 2);
    if (safe_suffix > checkpoint_.confirmed) {
      checkpoint_.confirmed = safe_suffix;
      checkpoint_.sample_id = segment.sample_ids.at(safe_suffix);
      if (Clock::now() - last_checkpoint_ >= 2s && !checkpoint_write_.valid() && !persist_async()) {
        pause("CHECKPOINT_UNAVAILABLE", "Failed to write the verified cutting progress.");
        return;
      }
    }
  }
}

void MissionNode::request_plan() {
  const auto area = test_ ? test_area_id_ : checkpoint_.area_id;
  if (map_.revision().empty() || (!test_ && map_.revision() != checkpoint_.map_revision)) {
    restart_required_ = !test_;
    pause("MAP_REVISION_CHANGED", "Review the map and explicitly restart the area.");
    return;
  }
  coverage_request_ =
      map_.coverage(area, coverage_settings_, test_ ? 0.0 : checkpoint_.angle_offset, mow_angle_absolute_);
  coverage_request_->header.stamp = now();
  send<Coverage>(coverage_client_, *coverage_request_, coverage_action_, 90);
}

std::string MissionNode::canonical_digest(const Coverage::Result& result) const {
  const auto& request = coverage_request_.value();
  Json payload{{"schema", 1},
               {"map_revision", request.map_revision},
               {"area_id", request.area_id},
               {"plan_id", result.plan_id},
               {"provider", result.provider},
               {"provider_version", result.provider_version},
               {"cut_width", request.cut_width},
               {"clearance_radius", request.clearance_radius},
               {"spacing", request.distance},
               {"angle", request.angle},
               {"outer_offset", request.outer_offset},
               {"fill_type", request.fill_type},
               {"outline_count", request.outline_count},
               {"outline_overlap_count", request.outline_overlap_count},
               {"skip_area_outline", request.skip_area_outline},
               {"skip_obstacle_outlines", request.skip_obstacle_outlines},
               {"skip_fill", request.skip_fill},
               {"allow_reverse", request.allow_reverse},
               {"allow_pivot", request.allow_pivot},
               {"min_turn_radius", request.min_turn_radius},
               {"segments", Json::array()}};
  for (const auto& segment : result.segments) {
    Json path{{"id", segment.id},
              {"kind", segment.kind},
              {"direction", segment.direction},
              {"frame", segment.path.header.frame_id},
              {"ids", segment.sample_ids},
              {"samples", Json::array()}};
    for (const auto& sample : segment.path.poses) {
      const auto& p = sample.pose.position;
      const auto& q = sample.pose.orientation;
      path["samples"].push_back(Json::array({p.x, p.y, p.z, q.x, q.y, q.z, q.w}));
    }
    payload["segments"].push_back(std::move(path));
  }
  return digest(payload.dump());
}

void MissionNode::accept_plan(const Coverage::Result& result) {
  if (!coverage_request_ || coverage_request_->map_revision != map_.revision() ||
      !result.plan_id.starts_with("plan:") || result.provider.empty() || result.provider_version.empty() ||
      result.segments.empty() || result.segments.size() > 20000) {
    throw std::invalid_argument("The coverage result has no executable plan identity.");
  }
  std::set<std::string> segment_ids;
  std::size_t sample_count = 0;
  bool has_cut = false;
  for (const auto& segment : result.segments) {
    const auto& path = segment.path;
    sample_count += path.poses.size();
    if (sample_count > 1000000 || segment.id.empty() || !segment_ids.insert(segment.id).second ||
        (segment.kind != Segment::CUT && segment.kind != Segment::TRANSFER) ||
        (segment.direction != Segment::FORWARD &&
         (segment.direction != Segment::REVERSE || !coverage_request_->allow_reverse)) ||
        path.header.frame_id != "map" || path.poses.size() < 2 || segment.sample_ids.size() != path.poses.size()) {
      throw std::invalid_argument("The coverage result has an invalid segment.");
    }
    has_cut = has_cut || segment.kind == Segment::CUT;
    std::set<std::string> ids;
    for (std::size_t i = 0; i < path.poses.size(); ++i) {
      const auto& pose = path.poses[i];
      const auto& position = pose.pose.position;
      const auto& q = pose.pose.orientation;
      const auto norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if (pose.header.frame_id != "map" || !std::isfinite(position.x) || !std::isfinite(position.y) ||
          !std::isfinite(position.z) || !(std::abs(norm - 1.) <= 0.02) || segment.sample_ids[i].empty() ||
          !ids.insert(segment.sample_ids[i]).second ||
          (i > 0 && distance(point(pose.pose), point(path.poses[i - 1].pose)) <= 1e-5)) {
        throw std::invalid_argument("The coverage result has an invalid or repeated sample.");
      }
    }
  }
  if (!has_cut) throw std::invalid_argument("The coverage plan has no cutting segments.");

  if (test_) {
    segments_ = result.segments;
    test_plan_id_ = result.plan_id;
    advance(Event::PlanReady, "BLADE_OFF_PLAN_READY", {});
    return;
  }

  const auto computed = canonical_digest(result);
  if (!checkpoint_.digest.empty()) {
    if (checkpoint_.digest != computed || checkpoint_.segment >= result.segments.size()) {
      restart_required_ = true;
      pause("RESTART_AREA_REQUIRED", "The regenerated plan differs from the verified checkpoint.");
      return;
    }
    const auto& saved = result.segments[checkpoint_.segment];
    if (checkpoint_.segment_id != saved.id || checkpoint_.confirmed + 1 >= saved.sample_ids.size() ||
        checkpoint_.sample_id != saved.sample_ids[checkpoint_.confirmed]) {
      restart_required_ = true;
      pause("RESTART_AREA_REQUIRED", "The saved path identity or original sample no longer matches.");
      return;
    }
  }
  segments_ = result.segments;
  checkpoint_.plan_id = result.plan_id;
  checkpoint_.provider = result.provider;
  checkpoint_.provider_version = result.provider_version;
  checkpoint_.digest = computed;
  checkpoint_.segment_id = segments_.at(checkpoint_.segment).id;
  checkpoint_.sample_id = segments_.at(checkpoint_.segment).sample_ids.at(checkpoint_.confirmed);
  if (!persist()) {
    pause("CHECKPOINT_UNAVAILABLE", "Could not write the accepted plan identity.");
    return;
  }
  publish_plan(segments_);
  advance(Event::PlanReady, "COVERAGE_PLAN_READY", {});
}

void MissionNode::publish_plan(const std::vector<Segment>& segments) {
  Json payload{{"map_revision", map_.revision()},
               {"job_id", checkpoint_.job_id},
               {"area_id", checkpoint_.area_id},
               {"plan_id", checkpoint_.plan_id},
               {"segments", Json::array()}};
  for (const auto& segment : segments) {
    Json output{{"kind", segment.kind == Segment::CUT ? "cut" : "transit"}, {"points", Json::array()}};
    for (const auto& sample : segment.path.poses) {
      output["points"].push_back(Json::array({sample.pose.position.x, sample.pose.position.y}));
    }
    payload["segments"].push_back(std::move(output));
  }
  std_msgs::msg::String message;
  message.data = payload.dump();
  plan_pub_->publish(message);
}

void MissionNode::finish_segment() {
  if (test_) {
    transition_to(state_, "BLADE_OFF_SEGMENT_VERIFIED", {});
    if (++test_segment_ < segments_.size()) {
      advance(Event::NextSegment, "BLADE_OFF_NEXT_SEGMENT", {});
    } else {
      advance(Event::Finished, "BLADE_OFF_TEST_FINISHED", {});
      test_ = false;
      segments_.clear();
    }
    return;
  }

  const auto& completed = segments_.at(checkpoint_.segment);
  checkpoint_.confirmed = completed.path.poses.size() - 1;
  transition_to(state_, completed.kind == Segment::CUT ? "SEGMENT_CUT" : "TRANSFER_VERIFIED", {});
  checkpoint_.confirmed = 0;
  Event event = Event::NextSegment;
  std::string reason = "NEXT_SEGMENT";
  std::string completed_job_id;
  if (++checkpoint_.segment < segments_.size()) {
    const auto& next = segments_[checkpoint_.segment];
    checkpoint_.segment_id = next.id;
    checkpoint_.sample_id = next.sample_ids.front();
  } else {
    auto area = std::ranges::find(map_.areas(), checkpoint_.area_id);
    if (area == map_.areas().end()) throw std::invalid_argument("The active area disappeared from the map.");
    reset_plan(checkpoint_);
    if (++area != map_.areas().end()) {
      checkpoint_.area_id = *area;
      event = Event::NextArea;
      reason = "NEXT_AREA";
    } else {
      reason = checkpoint_.skipped ? "JOB_FINISHED_WITH_SKIPS" : "JOB_VERIFIED_COMPLETE";
      completed_job_id = checkpoint_.job_id;
      if (!checkpoint_.skipped) {
        checkpoint_.angle_offset =
            std::remainder(checkpoint_.angle_offset + mow_angle_increment_, 2 * std::numbers::pi);
      }
      checkpoint_.job_id.clear();
      checkpoint_.area_id.clear();
      checkpoint_.map_revision.clear();
      checkpoint_.skipped = false;
      event = Event::Finished;
    }
  }
  if (!persist()) {
    pause("CHECKPOINT_UNAVAILABLE", "Could not record completed progress.");
    return;
  }
  advance(event, reason, {}, completed_job_id);
  if (event != Event::NextSegment) {
    segments_.clear();
    publish_plan({});
  }
}

void MissionNode::skip(bool area) {
  const auto current = conditions();
  if (!current.job_area_current) throw std::invalid_argument("The saved job area is no longer available.");
  const auto signal = outcome(state_, area ? Command::SkipArea : Command::SkipSegment, current);
  publish_outputs(true);
  cancel_goal();
  pending_skip_ = PendingSkip{area};
  dispatch_outcome(signal, "SKIP_REQUESTED", "Verifying the stopped action and the saved map before skipping.");
}

void MissionNode::finish_pending_skip(Clock::time_point current) {
  if (!pending_skip_) return;
  if (state_ != State::Paused || !storage_ok_) {
    pending_skip_.reset();
    return;
  }
  if (goal_ || !recovery_action_.empty()) return;
  auto& pending = *pending_skip_;
  if (pending.check_map_after == Clock::time_point{}) {
    pending.check_map_after = Clock::now();
    return;
  }
  // The map response must belong to a read issued after the owned action stopped.
  const bool checked = map_observed_ != Clock::time_point{} && map_observed_request_ >= pending.check_map_after;
  if (!checked && current - pending.check_map_after < 5s) return;
  const bool area = pending.area;
  pending_skip_.reset();
  if (!checked || !conditions().job_area_current) {
    transition_to(State::Paused, "JOB_AREA_UNAVAILABLE", "The skip was not applied. The job and progress were preserved.");
    return;
  }

  auto candidate = checkpoint_;
  candidate.skipped = true;
  candidate.confirmed = 0;
  const bool next_segment = !area && ++candidate.segment < segments_.size();
  std::string completed_job;
  if (next_segment) {
    candidate.segment_id = segments_[candidate.segment].id;
    candidate.sample_id = segments_[candidate.segment].sample_ids.front();
  } else {
    const auto active = std::ranges::find(map_.areas(), candidate.area_id);
    const auto next = std::next(active);
    reset_plan(candidate);
    if (next == map_.areas().end()) {
      completed_job = candidate.job_id;
      candidate.job_id.clear();
      candidate.area_id.clear();
      candidate.map_revision.clear();
      candidate.skipped = false;
    } else {
      candidate.area_id = *next;
    }
  }
  auto previous = std::exchange(checkpoint_, std::move(candidate));
  if (!persist()) {
    checkpoint_ = std::move(previous);
    pause("CHECKPOINT_UNAVAILABLE", "Could not durably record the skip.");
    return;
  }
  if (!completed_job.empty()) resume_after_charge_ = auto_armed_ = false;
  if (!next_segment) {
    segments_.clear();
    publish_plan({});
  }
  transition_to(State::Paused, area ? "AREA_SKIPPED" : "SEGMENT_SKIPPED",
                "Deliberate skip recorded separately from verified mowing.", completed_job);
}

}  // namespace openmower_mission
