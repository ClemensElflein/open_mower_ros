#pragma once

#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <deque>
#include <filesystem>
#include <future>
#include <functional>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_msgs/action/drive_on_heading.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <openmower_interfaces/msg/actuator_command.hpp>
#include <openmower_interfaces/msg/hardware_status.hpp>
#include <openmower_interfaces/msg/localization_status.hpp>
#include <openmower_interfaces/msg/mission_state.hpp>
#include <openmower_interfaces/srv/acknowledge_emergency.hpp>
#include <openmower_interfaces/srv/get_map.hpp>
#include <openmower_interfaces/srv/get_mission_state.hpp>
#include <openmower_interfaces/srv/mission_command.hpp>
#include <openmower_interfaces/srv/save_map.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <utility>

#include "openmower_mission/checkpoint.hpp"
#include "openmower_mission/graph.hpp"
#include "openmower_mission/map.hpp"
#include "openmower_mission/progress.hpp"

namespace openmower_mission {

class Receipts;

// Lyrical assigns an action UUID immediately before writing the send request.
// Persist that exact UUID here. Even a process death before the goal response
// leaves the next mission instance enough information to cancel only its goal.
template <typename Action>
class JournaledClient final : public rclcpp_action::Client<Action> {
 public:
  using BeforeSend = std::function<void(const std::string&, const rclcpp_action::GoalUUID&)>;
  /// Attach the pre-send journal callback to a ROS action client.
  JournaledClient(rclcpp::Node& node, const std::string& action, BeforeSend before_send)
      : rclcpp_action::Client<Action>(node.get_node_base_interface(), node.get_node_graph_interface(),
                                      node.get_node_logging_interface(), action),
        action_(action),
        before_send_(std::move(before_send)) {
  }

  /// Allocate the next goal's UUID in advance for asynchronous checkpointing.
  rclcpp_action::GoalUUID reserve_goal_id() {
    return prepared_id_.emplace(rclcpp_action::Client<Action>::generate_goal_id());
  }

  /// Abandon an unsent reservation so the next goal receives a different UUID.
  void discard_reserved_goal() { prepared_id_.reset(); }

 private:
  /// Consume a pre-journaled UUID or invoke the journal callback before returning a fresh one.
  rclcpp_action::GoalUUID generate_goal_id() override {
    if (prepared_id_) return *std::exchange(prepared_id_, std::nullopt);
    auto uuid = rclcpp_action::Client<Action>::generate_goal_id();
    before_send_(action_, uuid);
    return uuid;
  }
  std::string action_;
  BeforeSend before_send_;
  std::optional<rclcpp_action::GoalUUID> prepared_id_;
};

class MissionNode final : public rclcpp::Node {
 public:
  /// Restore checkpoint ownership and configure mission services, clients and periodic processing.
  MissionNode();
  /// Release the graph, storage and ROS resources owned by the mission.
  ~MissionNode() override;
  /// Attach optional chart visualization and register live parameter callbacks.
  void attach_viewer();

 private:
  using Hardware = openmower_interfaces::msg::HardwareStatus;
  using Localization = openmower_interfaces::msg::LocalizationStatus;
  using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
  using Velocity = geometry_msgs::msg::TwistStamped;
  using Actuator = openmower_interfaces::msg::ActuatorCommand;
  using Snapshot = openmower_interfaces::msg::MissionState;
  using Control = openmower_interfaces::srv::MissionCommand;
  using Inspect = openmower_interfaces::srv::GetMissionState;
  using Acknowledge = openmower_interfaces::srv::AcknowledgeEmergency;
  using GetMap = openmower_interfaces::srv::GetMap;
  using SaveMap = openmower_interfaces::srv::SaveMap;
  using BackUp = nav2_msgs::action::BackUp;
  using DriveOnHeading = nav2_msgs::action::DriveOnHeading;
  using Follow = nav2_msgs::action::FollowPath;
  using Navigate = nav2_msgs::action::NavigateToPose;
  using Spin = nav2_msgs::action::Spin;
  using Segment = openmower_interfaces::msg::CoverageSegment;
  using GoalStatus = action_msgs::msg::GoalStatusArray;
  using Cancel = action_msgs::srv::CancelGoal;

  enum class VelocitySource { Navigation, Perimeter, Recovery, Manual };

  struct Goal {
    std::uint64_t token{};
    State owner{State::Ready};
    Clock::time_point deadline{};
    Clock::time_point cancel_deadline{};
    Clock::time_point terminal_since{};
    std::function<bool()> terminal;
    std::function<bool()> retry_result;
    rclcpp::ClientBase::SharedPtr result_reader;
    std::function<void()> stop_callbacks;
    std::function<void()> cancel;
    std::function<bool()> submit;
    bool accepted{false};
    bool result_overdue{false};
    VelocitySource source{VelocitySource::Navigation};
    bool cancelling{false};
    bool reached_contact{false};
    bool retry_on_timeout{false};
    bool alignment{false};
  };

  struct TrackingObservation {
    geometry_msgs::msg::PoseStamped controller_pose;
    builtin_interfaces::msg::Time tracking_stamp;
    Observation independent;
    Clock::time_point received;
  };

  struct BladeSpinUp {
    Clock::time_point started;
    Clock::time_point powered{};
    bool direction_wait_observed{false};
  };

  struct PendingSkip {
    bool area;
    Clock::time_point check_map_after{};
  };

  struct Recording {
    Json map;
    std::string revision;
    std::string type{"mow"};
    std::vector<geometry_msgs::msg::Pose> samples;
    std::string area_id;
    bool automatic{true};
    bool collecting{false};
    bool neutral_seen{false};
    bool has_closed_polygon{false};
  };

  /// Advance the mission after servicing pending storage, recovery, feedback and interlock checks.
  void tick();
  /// Derive command and transition prerequisites from the current observations and checkpoint.
  Conditions conditions() const;
  /// Check both ROS stamp age and steady time since receipt against a timeout in seconds.
  bool fresh(const builtin_interfaces::msg::Time& stamp, Clock::time_point received, double seconds) const;
  /// Require recent online hardware status with a session identifier.
  bool hardware_fresh() const;
  /// Check that the independent pose is at most one second old on both clocks.
  bool pose_fresh() const;
  /// Require qualifying RPM measured after the active blade request.
  bool blade_running() const;
  /// Explain missing blade motion evidence or return an empty view when confirmed.
  std::string_view blade_running_issue() const;
  /// Require fresh, valid feedback at or below 5 RPM in either direction.
  bool blade_stopped() const;
  /// Check the stored rest obligation and reject blade-off travel if measured rotation persists.
  bool blade_off_motion_ready() const;
  /// Match fresh blade feedback to a nonzero request ID and expected hardware state.
  bool blade_status_matches(std::uint64_t request, std::uint8_t evidence) const;
  /// Clear the rest obligation only after matching feedback both before and after the write.
  bool advance_blade_rest_clear();
  /// Combine the configured spin-up interval with any required hardware power hold.
  Clock::duration blade_rest_timeout() const;
  /// Check whether hardware is waiting for standstill before switching direction.
  bool blade_direction_waiting() const;
  /// Verify the requested direction is supported and the powered blade has reached speed.
  bool blade_spinup_confirmed() const;
  /// Track direction and power acknowledgement timing and return a fault code on timeout.
  std::string_view blade_spinup_fault();
  /// Choose a supported direction, retaining the job's choice across resumes.
  void choose_blade_direction(bool new_job, bool manual);
  /// Publish current drive and blade permissions, forcing zero demand when inhibited.
  void publish_outputs(bool inhibit = false);
  /// End manual blade operation and report the reason in the mission state.
  void stop_manual_mowing(std::string code);
  /// Publish the selected station as a localization reference.
  void publish_dock_reference();
  /// Publish the mission snapshot and optionally a transition event with the completed job ID.
  void publish_state(bool event = false, std::string_view completed_job = {});
  /// Assemble the public mission state, progress and command availability.
  Snapshot snapshot() const;
  /// Apply entry bookkeeping, reset obsolete motion state and publish the transition.
  void transition_to(State next, std::string code = {}, std::string detail = {}, std::string_view completed_job = {});
  /// Resolve a mission event against current conditions and dispatch its chart outcome.
  void advance(Event event, std::string code = {}, std::string detail = {}, std::string_view completed_job = {});
  /// Commit a chart outcome while managing motion permissions across the transition.
  void dispatch_outcome(std::string_view outcome, std::string code = {}, std::string detail = {},
                        std::string_view completed_job = {});
  /// Translate a chart ID into its built-in behavior or a passive extension state.
  void enter_graph_state(std::string id, std::string code, std::string detail, std::string_view completed_job = {});
  /// Drain asynchronous chart entries and handle plugin completion or failure.
  void observe_graph();
  /// Record a chart failure once and enter emergency handling if needed.
  void chart_fault(const std::string& detail);
  /// Inhibit motion, cancel the owned goal and save progress before dispatching a fault.
  void pause(std::string code, std::string detail);
  /// Latch an emergency, disarm automatic work, cancel motion and interrupt the chart.
  void trip(std::string code, std::string detail);
  enum class CheckpointWrite { Current, ClearBladeRest };
  /// Finish earlier writes before synchronously saving the current checkpoint.
  bool persist();
  /// Queue one checkpoint copy for background writing if storage is healthy and idle.
  bool persist_async(CheckpointWrite kind = CheckpointWrite::Current);
  /// Wait for the pending write and record when fresh blade-rest confirmation may begin.
  bool finish_checkpoint_write();
  /// Mark storage unavailable, log the exception and inhibit outputs.
  void checkpoint_write_failed(const std::exception& error);
  /// Track advancing hardware status and revoke outstanding permissions on a session change.
  void receive_hardware(const Hardware& status);
  /// Validate and limit velocity commands from the selected motion source.
  void receive_velocity(const Velocity& velocity, VelocitySource source);
  /// Request the current vector map and track the revision observed by the mission.
  void request_map();
  /// Poll Nav2 lifecycle readiness without blocking mission callbacks.
  void poll_navigation();
  /// Require a recent active Nav2 reply when lifecycle checks are enabled.
  bool navigation_ready() const;
  /// Explain why Nav2 is unavailable and include the diagnostic reason token.
  std::string navigation_detail() const;
  /// Request hardware latch release and wait for independent status confirmation.
  void acknowledge();
  /// Deduplicate requests through durable receipts and return the recorded command outcome.
  void handle(const Control::Request& request, Control::Response& response);
  /// Apply an admitted command and return a reason code on rejection.
  std::string_view command(Command command, const std::string& argument);
  /// Prepare a new job, resume or navigation test and recheck readiness after persistence.
  std::string_view start(Command command, const std::string& area);
  /// Handle automatic return and require sustained charging readiness before starting or resuming.
  void tick_schedule();
  /// Start the next state-specific operation when no action or recovery is outstanding.
  void tick_run();
  /// Append a sufficiently separated map pose and publish the current draft path.
  void record_sample();
  /// Validate and append a completed polygon or dock pair to the draft map.
  void finish_recording_part();
  /// Start or stop collection, closing a pending boundary before collecting obstacles.
  void toggle_recording();
  /// Record the approach then the charging pose and save the completed station.
  void sample_dock();
  /// Reload the map draft while preserving collection mode and joystick neutral evidence.
  void reset_recording_draft();
  /// Classify and submit the recording, restoring the editable draft on preparation failure.
  void save_recording(const std::string& kind, bool keep_recording = false);
  /// Submit a map write against the expected revision and handle its asynchronous result.
  void commit_map(std::string revision, std::string data, bool clearing, bool keep_recording = false);
  /// Clear plan identity and progress while preserving the surrounding job.
  void reset_plan(Checkpoint& checkpoint);

  /// Register validation and post-commit handlers for live mission parameters.
  void initialize_live_tuning();
  /// Request coverage for the selected area only if the saved map revision still matches.
  void request_plan();
  /// Validate planner output and match saved plan identity and progress before use.
  void accept_plan(const Coverage::Result& result);
  /// Publish the current coverage segments for inspection, including an empty plan on reset.
  void publish_plan(const std::vector<Segment>& segments);
  /// Hash planning inputs and returned segment geometry in a deterministic representation.
  std::string canonical_digest(const Coverage::Result& result) const;
  /// Send a navigation goal for a stamped pose in the map frame.
  void start_navigation(const geometry_msgs::msg::Pose& goal);
  /// Test position and yaw at the next uncompleted path suffix.
  bool segment_start_aligned() const;
  /// Detect a shared outline vertex eligible for an in-place turn.
  bool is_outline_corner() const;
  /// Handle a nearby outline corner by confirming alignment or requesting a checked spin.
  bool align_outline_corner();
  /// Start a bounded backup or forward maneuver subject to dock, odometry and blade checks.
  void start_recovery_motion();
  /// Request approach recovery if retries and current conditions permit it, otherwise pause.
  void retry_approach(const std::string& detail);
  /// Stop on global localization loss and report whether recovery or a pause consumed this tick.
  bool wait_for_global_fix();
  /// Refresh or withdraw the temporary costmap obstacle for outline entry.
  void publish_outline_approach();
  /// Handle dock contact, limiting any remaining motion to the active ingress goal.
  bool hold_for_contact();
  /// Submit the remaining path with the selected controller and optionally verify cutting progress.
  void start_follow(nav_msgs::msg::Path path, const std::string& controller, bool verify_cut);
  /// Build an ingress path along the dock axis including the bounded contact search.
  nav_msgs::msg::Path dock_path() const;
  /// Generate a departure from the measured pose and retain its endpoints for verification.
  nav_msgs::msg::Path undock_path();
  /// Stop the active goal and defer a segment or area skip pending map validation.
  void skip(bool area);
  /// Commit a skip only after goal ownership clears and a subsequent map read confirms the area.
  void finish_pending_skip(Clock::time_point current);
  /// Advance verified progress to the next segment, area or completed job and persist it.
  void finish_segment();
  /// Handle an unsuccessful docking attempt under the configured retry policy.
  void dock_failed(const std::string& detail);
  /// Validate tracking feedback against current localization and blade evidence before queueing it.
  void verify_progress(const Follow::Feedback& feedback);
  /// Resolve queued poses in order and advance only independently verified progress.
  void drain_tracking_observations();
  /// Pair the independent map pose and timestamp with a controller suffix index.
  Observation pose_observation(std::size_t controller_index) const;
  /// Add segment, next sample and observed pose context to a tracking failure.
  std::string tracking_detail(std::string_view reason) const;
  /// Inhibit output and cancel the owned goal or discard an unsent reservation.
  void cancel_goal(bool reached_contact = false);
  /// Enter stopped recovery if the checkpoint records an unresolved action.
  bool begin_recovery();
  /// Retry cancellation only for the validated action name and nonzero journaled UUID.
  void recover_goal();
  /// Retire the recovery client after durably clearing terminal goal ownership.
  void finish_recovery();
  /// Detect terminal status, retry a missing result and stop waiting at the result deadline.
  bool await_terminal_result(Clock::time_point current);
  /// Resolve the recorded UUID on terminal status or renew retries on a new execution phase.
  void check_recovery_status(const GoalStatus& status);
  /// Reconcile a completed action with its owning state and the evidence required for success.
  void goal_finished(State owner, bool success, bool reached_contact, const std::string& detail,
                     bool blade_confirmed = false);

  /// Track a single action with journaled ownership, bounded execution and scoped result callbacks.
  template <typename Action>
  bool send(const typename rclcpp_action::Client<Action>::SharedPtr& client, const typename Action::Goal& request,
            const std::string& action, double timeout);

  State state_{State::Ready};
  std::unique_ptr<Graph> graph_;
  std::string graph_state_id_;
  std::string passive_origin_;
  std::string passive_map_revision_;
  bool idle_entry_pending_{false};
  bool has_idle_extension_{false};
  bool graph_trip_pending_{false};
  bool chart_failed_{false};
  std::shared_ptr<void> viewer_;
  std::unique_ptr<Receipts> receipts_;
  Clock::time_point started_{Clock::now()};
  Clock::time_point entered_{started_};
  Clock::time_point last_checkpoint_{started_};
  Clock::time_point last_map_request_{};
  Clock::time_point navigation_observed_{};
  Clock::time_point navigation_requested_{};
  Clock::time_point action_wait_since_{};
  Clock::time_point map_observed_{};
  Clock::time_point map_observed_request_{};
  Clock::time_point last_dock_reference_{};
  Clock::time_point ack_deadline_{};
  Clock::time_point dry_after_{};
  Clock::time_point rain_started_{};
  Clock::time_point acquisition_since_{};
  Clock::time_point dock_lost_since_{};
  Clock::time_point readiness_since_{};
  Clock::time_point last_tracking_feedback_{};
  Clock::time_point fix_lost_since_{};
  Clock::time_point dock_contact_since_{};
  Clock::time_point last_outline_approach_{};
  std::filesystem::path checkpoint_path_;
  std::unique_ptr<CheckpointLock> checkpoint_lock_;
  Checkpoint checkpoint_;
  std::future<void> checkpoint_write_;
  CheckpointWrite checkpoint_write_kind_{CheckpointWrite::Current};
  bool storage_ok_{true};
  bool require_nav2_lifecycle_{true};
  bool navigation_active_{false};
  bool navigation_service_discovered_{false};
  bool navigation_request_timed_out_{false};
  double action_ready_timeout_{15.0};
  std::optional<std::int64_t> nav_ready_request_id_;
  std::optional<std::int64_t> map_request_id_;
  bool ack_pending_{false};
  bool recording_pending_{false};
  bool restart_required_{false};
  bool test_{false};
  bool auto_armed_{false};
  bool auto_return_{false};
  bool resume_after_charge_{false};
  bool rain_hold_{false};
  bool redock_enabled_{false};
  bool redock_armed_{false};
  bool redocking_{false};
  bool fixed_undock_angle_{true};
  bool curved_undock_{true};
  bool manual_mowing_{false};
  bool manual_pause_mowing_{false};
  bool randomize_mow_motor_direction_{false};
  bool blade_reverse_{false};
  bool wait_for_blade_stop_{false};
  std::optional<bool> last_powered_blade_direction_;
  std::optional<bool> job_blade_reverse_;
  bool add_fake_obstacle_{false};
  bool outline_approach_active_{false};
  bool outline_approach_applied_{false};
  bool manual_blade_confirmed_{false};
  std::optional<BladeSpinUp> blade_spinup_;
  bool reverse_undock_{true};
  bool perimeter_undock_{false};
  int perimeter_signal_{};
  int rain_mode_{};
  double battery_ready_seconds_{30};
  double rain_debounce_seconds_{10};
  double rain_delay_seconds_{900};
  double dock_approach_distance_{1.0};
  double dock_contact_search_distance_{0.12};
  double undock_distance_{-1.0};
  double undock_angled_distance_{};
  double undock_angle_{};
  double dock_wait_seconds_{};
  double undock_wait_seconds_{};
  double gps_convergence_seconds_{};
  double gps_timeout_{};
  double max_position_accuracy_{0.2};
  double docking_extra_time_{};
  double settle_seconds_{2.0};
  unsigned dock_retry_limit_{2};
  double spinup_rpm_{700};
  double spinup_seconds_{8};
  double max_cut_speed_{0.5};
  double corridor_{0.13};
  double endpoint_tolerance_{0.12};
  double drive_limit_{0.75};
  double turn_limit_{1.5};
  double sample_spacing_{0.2};
  double mow_angle_increment_{0};
  std::string mode_;
  std::string navigate_action_;
  std::string follow_action_;
  std::string coverage_action_;
  std::string perimeter_action_;
  std::string backup_action_;
  std::string spin_action_;
  std::string forward_action_;
  std::string follow_controller_;
  std::string path_handler_;
  std::string goal_checker_;
  std::string cut_goal_checker_;
  std::string progress_checker_;
  std::string dock_controller_;
  unsigned dock_retries_{};
  unsigned approach_attempts_{};
  unsigned max_first_point_attempts_{3};
  std::uint64_t revision_{};
  std::uint64_t sequence_{};
  std::uint64_t goal_token_{};
  std::string instance_id_;
  std::uint64_t outing_sequence_{};
  std::string outing_job_id_;
  std::string reason_;
  std::string detail_;
  std::string request_id_;
  std::string ack_session_;
  std::string recovery_action_;
  std::optional<rclcpp::Time> ack_confirm_after_;
  std::optional<std::int64_t> ack_request_id_;
  std::optional<rclcpp::Time> first_charge_stamp_;
  std::uint64_t blade_power_request_{}, blade_rest_request_{};
  struct BladeRestClear {
    std::string session;
    std::uint64_t request;
    std::optional<rclcpp::Time> feedback_after;
  };
  std::optional<BladeRestClear> blade_rest_clear_;
  std::optional<rclcpp::Time> outline_requested_after_;
  std::size_t last_controller_index_{};
  Clock::time_point recovery_last_cancel_{};
  std::optional<std::int64_t> recovery_cancel_request_;
  unsigned recovery_attempts_{};
  std::int8_t recovery_status_{};
  std::optional<Goal> goal_;
  std::optional<Progress> progress_;
  std::deque<TrackingObservation> tracking_observations_;
  std::optional<Observation> cut_result_observation_;
  std::optional<geometry_msgs::msg::Pose> recovery_start_;
  std::optional<geometry_msgs::msg::Pose> undock_start_;
  std::optional<geometry_msgs::msg::Pose> undock_end_;
  bool undock_motion_permitted_{false};
  std::optional<Recording> recording_;
  std::optional<PendingSkip> pending_skip_;
  std::optional<Hardware> hardware_;
  std::optional<Localization> localization_;
  std::optional<Pose> pose_;
  std::optional<Velocity> nav_velocity_;
  std::optional<Velocity> manual_velocity_;
  Clock::time_point hardware_received_{};
  Clock::time_point localization_received_{};
  Clock::time_point pose_received_{};
  Clock::time_point nav_received_{};
  Clock::time_point manual_received_{};
  rclcpp::Time nav_armed_after_{0, 0, RCL_ROS_TIME};
  rclcpp::Time manual_armed_after_{0, 0, RCL_ROS_TIME};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  Map map_;
  Coverage::Goal coverage_settings_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr tune_validation_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr tune_commit_;
  bool mow_angle_absolute_{false};
  std::optional<Coverage::Goal> coverage_request_;
  std::vector<Segment> segments_;
  std::string test_area_id_;
  std::string test_plan_id_;
  std::size_t test_segment_{};
  rclcpp::Publisher<Actuator>::SharedPtr actuator_pub_;
  rclcpp::Publisher<Snapshot>::SharedPtr state_pub_;
  rclcpp::Publisher<Snapshot>::SharedPtr event_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr recording_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gnss_pub_;
  rclcpp::Publisher<Pose>::SharedPtr dock_reference_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr outline_approach_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr plan_pub_;
  rclcpp::Subscription<Hardware>::SharedPtr hardware_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr outline_approach_sub_;
  rclcpp::Subscription<Localization>::SharedPtr localization_sub_;
  rclcpp::Subscription<Pose>::SharedPtr pose_sub_;
  rclcpp::Subscription<Velocity>::SharedPtr nav_sub_;
  rclcpp::Subscription<Velocity>::SharedPtr perimeter_sub_;
  rclcpp::Subscription<Velocity>::SharedPtr recovery_velocity_sub_;
  rclcpp::Subscription<Velocity>::SharedPtr manual_sub_;
  rclcpp::Subscription<GoalStatus>::SharedPtr recovery_sub_;
  rclcpp::Client<Cancel>::SharedPtr recovery_client_;
  rclcpp::Service<Control>::SharedPtr command_srv_;
  rclcpp::Service<Inspect>::SharedPtr inspect_srv_;
  rclcpp::Client<GetMap>::SharedPtr map_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav_ready_client_;
  rclcpp::Client<SaveMap>::SharedPtr save_client_;
  rclcpp::Client<Acknowledge>::SharedPtr ack_client_;
  rclcpp_action::Client<Coverage>::SharedPtr coverage_client_;
  std::shared_ptr<JournaledClient<Follow>> follow_client_;
  rclcpp_action::Client<Follow>::SharedPtr perimeter_client_;
  rclcpp_action::Client<Navigate>::SharedPtr navigate_client_;
  rclcpp_action::Client<Spin>::SharedPtr spin_client_;
  rclcpp_action::Client<BackUp>::SharedPtr backup_client_;
  rclcpp_action::Client<DriveOnHeading>::SharedPtr forward_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace openmower_mission
