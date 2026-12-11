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
  JournaledClient(rclcpp::Node& node, const std::string& action, BeforeSend before_send)
      : rclcpp_action::Client<Action>(node.get_node_base_interface(), node.get_node_graph_interface(),
                                      node.get_node_logging_interface(), action),
        action_(action),
        before_send_(std::move(before_send)) {
  }

  rclcpp_action::GoalUUID reserve_goal_id() {
    return prepared_id_.emplace(rclcpp_action::Client<Action>::generate_goal_id());
  }

  void discard_reserved_goal() { prepared_id_.reset(); }

 private:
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
  MissionNode();
  ~MissionNode() override;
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
    bool legacy{false};
  };

  void tick();
  Conditions conditions() const;
  bool fresh(const builtin_interfaces::msg::Time& stamp, Clock::time_point received, double seconds) const;
  bool hardware_fresh() const;
  bool pose_fresh() const;
  bool blade_running() const;
  std::string_view blade_running_issue() const;
  bool blade_stopped() const;
  bool blade_off_motion_ready() const;
  bool blade_status_matches(std::uint64_t request, std::uint8_t evidence) const;
  bool advance_blade_rest_clear();
  Clock::duration blade_rest_timeout() const;
  bool blade_direction_waiting() const;
  bool blade_spinup_confirmed() const;
  std::string_view blade_spinup_fault();
  void choose_blade_direction(bool new_job, bool manual);
  void publish_outputs(bool inhibit = false);
  void stop_manual_mowing(std::string code);
  void publish_dock_reference();
  void publish_state(bool event = false, std::string_view completed_job = {});
  Snapshot snapshot() const;
  void transition_to(State next, std::string code = {}, std::string detail = {}, std::string_view completed_job = {});
  void advance(Event event, std::string code = {}, std::string detail = {}, std::string_view completed_job = {});
  void dispatch_outcome(std::string_view outcome, std::string code = {}, std::string detail = {},
                        std::string_view completed_job = {});
  void enter_graph_state(std::string id, std::string code, std::string detail, std::string_view completed_job = {});
  void observe_graph();
  void chart_fault(const std::string& detail);
  void pause(std::string code, std::string detail);
  void trip(std::string code, std::string detail);
  enum class CheckpointWrite { Current, ClearBladeRest };
  bool persist();
  bool persist_async(CheckpointWrite kind = CheckpointWrite::Current);
  bool finish_checkpoint_write();
  void checkpoint_write_failed(const std::exception& error);
  void receive_hardware(const Hardware& status);
  void receive_velocity(const Velocity& velocity, VelocitySource source);
  void request_map();
  void poll_navigation();
  bool navigation_ready() const;
  std::string navigation_detail() const;
  void acknowledge();
  void handle(const Control::Request& request, Control::Response& response);
  std::string_view command(Command command, const std::string& argument);
  std::string_view start(Command command, const std::string& area);
  void tick_schedule();
  void tick_run();
  void record_sample();
  void finish_recording_part();
  void toggle_recording();
  void sample_dock();
  void reset_recording_draft(bool preserve_collection_mode);
  void save_recording(const std::string& kind, bool keep_recording = false);
  void commit_map(std::string revision, std::string data, bool clearing, bool keep_recording = false);
  void reset_plan(Checkpoint& checkpoint);

  void initialize_live_tuning();
  void request_plan();
  void accept_plan(const Coverage::Result& result);
  void publish_plan(const std::vector<Segment>& segments);
  std::string canonical_digest(const Coverage::Result& result) const;
  void start_navigation(const geometry_msgs::msg::Pose& goal);
  bool segment_start_aligned() const;
  bool is_outline_corner() const;
  bool align_outline_corner();
  void start_recovery_motion();
  void retry_approach(const std::string& detail);
  bool wait_for_global_fix();
  void publish_outline_approach();
  bool hold_for_contact();
  void start_follow(nav_msgs::msg::Path path, const std::string& controller, bool verify_cut);
  nav_msgs::msg::Path dock_path() const;
  nav_msgs::msg::Path undock_path();
  void skip(bool area);
  void finish_pending_skip(Clock::time_point current);
  void finish_segment();
  void dock_failed(const std::string& detail);
  void verify_progress(const Follow::Feedback& feedback);
  void drain_tracking_observations();
  Observation pose_observation(std::size_t controller_index) const;
  std::string tracking_detail(std::string_view reason) const;
  void cancel_goal(bool reached_contact = false);
  bool begin_recovery();
  void recover_goal();
  void finish_recovery();
  bool await_terminal_result(Clock::time_point current);
  void check_recovery_status(const GoalStatus& status);
  void goal_finished(State owner, bool success, bool reached_contact, const std::string& detail,
                     bool blade_confirmed = false);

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
