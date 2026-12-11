#include "openmower_mission/node.hpp"

#include <sqlite3.h>

#include <algorithm>
#include <ament_index_cpp/get_package_share_path.hpp>
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <utility>
#include <yasmin_viewer/yasmin_viewer_pub.hpp>

namespace openmower_mission {
namespace {

using namespace std::chrono_literals;

template <typename Action>
auto journaled_client(rclcpp::Node& node, const std::string& action,
                      typename JournaledClient<Action>::BeforeSend before_send) {
  auto client = std::make_shared<JournaledClient<Action>>(node, action, std::move(before_send));
  node.get_node_waitables_interface()->add_waitable(client, nullptr);
  return client;
}

std::string random_id() {
  std::random_device device;
  std::string id(32, '0');
  for (auto& character : id) character = "0123456789abcdef"[device() & 15U];
  return id;
}

std::string message_for(std::string_view code) {
  if (code == "HARDWARE_STATUS_STALE") return "Wait for fresh hardware status and check the mower connection.";
  if (code == "EMERGENCY_CAUSE_NOT_CLEAR") return "Clear the physical emergency cause and wait for fresh status.";
  if (code == "EMERGENCY_ACKNOWLEDGEMENT_REQUIRED")
    return "Acknowledge the emergency before giving a separate command.";
  if (code == "PREVIOUS_GOAL_NOT_IDLE") return "Wait for the previous action to stop.";
  if (code == "LOCALIZATION_NOT_READY") return "Wait for a usable pose and heading.";
  if (code == "MAP_UNAVAILABLE") return "Wait for the map service to report a current map revision.";
  if (code == "NO_MOWING_AREA") return "Record an active mowing area.";
  if (code == "JOB_AREA_UNAVAILABLE") return "Restore the job's map and active area, or explicitly restart an area.";
  if (code == "PASSIVE_STATE_ACTIVE") return "Wait for the current passive behavior or pause it.";
  if (code == "NAVIGATION_NOT_READY") return "Check Nav2 lifecycle readiness in the mission status.";
  if (code == "NO_DOCK") return "Record a docking station and its approach.";
  if (code == "MANUAL_INPUT_REQUIRED") return "Hold a fresh manual drive input before starting the blade.";
  if (code == "MANUAL_MOWING_DOCKED") return "Leave the charging station before starting manual mowing.";
  if (code == "MANUAL_MOWING_HOLD") return "Clear the manual mowing hold before starting or resuming.";
  if (code == "MOWER_DISABLED") return "Mowing is disabled. A blade-off navigation test is available when ready.";
  if (code == "BLADE_DIRECTION_WAIT_TIMEOUT") return "Inspect the blade controller's direction guard.";
  if (code == "BLADE_SPINUP_FEEDBACK_UNAVAILABLE") return "Restore fresh measured blade feedback before starting.";
  if (code == "BLADE_SPINUP_TIMEOUT") return "The blade did not reach the configured measured RPM.";
  if (code == "BLADE_REST_UNCONFIRMED") return "Wait for the hardware to confirm the blade has stopped.";
  if (code == "BLADE_CONFIRMATION_UNAVAILABLE")
    return "Check blade configuration, firmware support and RPM feedback, or run a blade-off navigation test.";
  if (code == "RESTART_AREA_REQUIRED") return "Review the changed map or plan and explicitly restart the area.";
  if (code == "RAIN_HOLD") return "Wait for the rain delay to expire.";
  if (code == "CHARGE_OR_COOLING_HOLD") return "Wait for charging or cooling.";
  if (code == "CHECKPOINT_UNAVAILABLE") return "Check access to the mission data directory.";
  if (code == "STALE_STATE_REVISION") return "Fetch the latest mission state before retrying.";
  if (code == "REQUEST_PENDING") return "Wait for the pending operation.";
  if (code == "RETURN_TO_DOCK_PENDING") return "Wait for the return to dock or issue Pause to cancel it.";
  if (code == "STOP_MISSION_FIRST") return "Pause the mower before issuing this command.";
  if (code == "NOT_RECORDING") return "Start map recording first.";
  if (code == "POSITION_NOT_READY") return "Wait for a current map position before adding a sample.";
  if (code == "NO_EMERGENCY_TO_ACKNOWLEDGE") return "The mission has no emergency latch.";
  if (code == "NO_ACTIVE_MOWING_JOB") return "There is no interrupted mowing job.";
  if (code == "NO_ACTIVE_SEGMENT") return "There is no planned segment to skip.";
  if (code == "NOT_RUNNING") return "The mission is already stopped.";
  if (code == "DRIVE_NOT_READY") return "Check the hardware interlock and drive readiness.";
  if (code == "UNKNOWN_COMMAND") return "Use a command listed in the mission snapshot.";
  return std::string(code);
}

bool valid_pose(const geometry_msgs::msg::Pose& pose) {
  const auto& q = pose.orientation;
  const auto norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) && std::isfinite(pose.position.z) &&
         std::abs(norm - 1.0) < 0.02;
}

bool valid_velocity(const geometry_msgs::msg::Twist& twist) {
  return std::isfinite(twist.linear.x) && std::isfinite(twist.angular.z) && twist.linear.y == 0. &&
         twist.linear.z == 0. && twist.angular.x == 0. && twist.angular.y == 0.;
}

bool valid_request_id(std::string_view id) {
  return !id.empty() && id.size() <= 128 &&
         std::ranges::all_of(id, [](unsigned char ch) { return ch >= 33 && ch <= 126; });
}

}  // namespace

class Receipts {
  struct Close {
    void operator()(sqlite3* db) const {
      sqlite3_close(db);
    }
  };
  struct Finalize {
    void operator()(sqlite3_stmt* statement) const {
      sqlite3_finalize(statement);
    }
  };
  using Statement = std::unique_ptr<sqlite3_stmt, Finalize>;
  std::unique_ptr<sqlite3, Close> database_;

  Statement query(const char* sql) {
    sqlite3_stmt* raw = nullptr;
    if (sqlite3_prepare_v2(database_.get(), sql, -1, &raw, nullptr) != SQLITE_OK) {
      throw std::runtime_error(sqlite3_errmsg(database_.get()));
    }
    return Statement(raw);
  }

  static void bind(sqlite3_stmt* statement, int index, const std::string& value) {
    if (sqlite3_bind_text(statement, index, value.data(), static_cast<int>(value.size()), SQLITE_TRANSIENT) !=
        SQLITE_OK) {
      throw std::runtime_error("Cannot bind command receipt");
    }
  }

  void done(sqlite3_stmt* statement) {
    if (sqlite3_step(statement) != SQLITE_DONE) throw std::runtime_error(sqlite3_errmsg(database_.get()));
  }

 public:
  explicit Receipts(std::filesystem::path path) {
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
    sqlite3* db = nullptr;
    const auto rc = sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE, nullptr);
    database_.reset(db);
    if (rc != SQLITE_OK ||
        sqlite3_exec(db,
                     "PRAGMA synchronous=FULL;"
                     "CREATE TABLE IF NOT EXISTS command_receipt("
                     "request_id TEXT PRIMARY KEY, fingerprint TEXT NOT NULL, accepted INTEGER NOT NULL,"
                     "revision INTEGER NOT NULL, reason TEXT NOT NULL, message TEXT NOT NULL);",
                     nullptr, nullptr, nullptr) != SQLITE_OK) {
      throw std::runtime_error("Cannot initialize mission receipt database");
    }
  }

  bool get(const std::string& id, const std::string& fingerprint, std::uint64_t revision,
           openmower_interfaces::srv::MissionCommand::Response& response) {
    auto statement = query(
        "SELECT fingerprint, accepted, revision, reason, message FROM command_receipt "
        "WHERE request_id=?1;");
    bind(statement.get(), 1, id);
    const auto rc = sqlite3_step(statement.get());
    if (rc == SQLITE_DONE) return false;
    if (rc != SQLITE_ROW) throw std::runtime_error(sqlite3_errmsg(database_.get()));
    const auto column = [&](int index) {
      return std::string(reinterpret_cast<const char*>(sqlite3_column_text(statement.get(), index)));
    };
    if (column(0) == fingerprint) {
      response.accepted = sqlite3_column_int(statement.get(), 1) != 0;
      response.revision = static_cast<std::uint64_t>(sqlite3_column_int64(statement.get(), 2));
      response.reason_code = column(3);
      response.message = column(4);
    } else {
      response.accepted = false;
      response.revision = revision;
      response.reason_code = "REQUEST_ID_CONFLICT";
      response.message = "This request ID already belongs to a different command.";
    }
    return true;
  }

  void reserve(const std::string& id, const std::string& fingerprint, std::uint64_t revision) {
    auto statement = query(
        "INSERT INTO command_receipt VALUES (?1, ?2, 0, ?3, 'COMMAND_INTERRUPTED',"
        "'Execution was interrupted. Inspect the current state before issuing a new command.');");
    bind(statement.get(), 1, id);
    bind(statement.get(), 2, fingerprint);
    sqlite3_bind_int64(statement.get(), 3, static_cast<sqlite3_int64>(revision));
    done(statement.get());
  }

  void finish(const std::string& id, const openmower_interfaces::srv::MissionCommand::Response& response) {
    auto statement =
        query("UPDATE command_receipt SET accepted=?1, revision=?2, reason=?3, message=?4 WHERE request_id=?5;");
    sqlite3_bind_int(statement.get(), 1, response.accepted);
    sqlite3_bind_int64(statement.get(), 2, static_cast<sqlite3_int64>(response.revision));
    bind(statement.get(), 3, response.reason_code);
    bind(statement.get(), 4, response.message);
    bind(statement.get(), 5, id);
    done(statement.get());
  }
};

MissionNode::MissionNode() : Node("openmower_mission") {
  instance_id_ = random_id();
  revision_ = static_cast<std::uint64_t>(started_.time_since_epoch().count());
  sequence_ = revision_;
  checkpoint_path_ = declare_parameter<std::string>("checkpoint_path", "mission.checkpoint");
  checkpoint_lock_ = std::make_unique<CheckpointLock>(checkpoint_path_);
  auto chart_path = declare_parameter<std::string>("chart_path", "");
  if (chart_path.empty()) {
    chart_path = (ament_index_cpp::get_package_share_path("openmower_mission") / "graph" / "mission_v1.xml").string();
  }
  declare_parameter("enable_mower", false);
  mode_ = declare_parameter<std::string>("mode", "manual");
  if (mode_ != "manual" && mode_ != "semi_auto" && mode_ != "auto") {
    throw std::invalid_argument("mode must be manual, semi_auto or auto");
  }
  navigate_action_ = declare_parameter<std::string>("navigate_action", "navigate_to_pose");
  follow_action_ = declare_parameter<std::string>("follow_action", "follow_path");
  spin_action_ = declare_parameter<std::string>("spin_action", "spin");
  backup_action_ = declare_parameter<std::string>("backup_action", "backup");
  forward_action_ = declare_parameter<std::string>("forward_action", "drive_on_heading");
  coverage_action_ = declare_parameter<std::string>("coverage_action", "coverage/plan");
  perimeter_action_ = declare_parameter<std::string>("perimeter_action", "perimeter/follow_path");
  perimeter_signal_ = declare_parameter("perimeter_signal", 0);
  perimeter_undock_ = declare_parameter("perimeter_undock", false);
  if (perimeter_signal_ < -2 || perimeter_signal_ > 2 || (perimeter_undock_ && perimeter_signal_ == 0)) {
    throw std::invalid_argument("Invalid perimeter signal or undocking configuration");
  }
  const std::set<std::string> actions{navigate_action_, follow_action_,  coverage_action_, perimeter_action_,
                                      backup_action_,   forward_action_, spin_action_};
  if (actions.size() != 7 || actions.contains("")) {
    throw std::invalid_argument("Mission actions must have distinct endpoints");
  }
  follow_controller_ = declare_parameter<std::string>("follow_controller_id", "FollowPath");
  dock_controller_ = declare_parameter<std::string>("dock_controller_id", "DockPath");
  path_handler_ = declare_parameter<std::string>("follow_path_handler_id", "PathHandler");
  goal_checker_ = declare_parameter<std::string>("follow_goal_checker_id", "general_goal_checker");
  cut_goal_checker_ = declare_parameter<std::string>("cut_goal_checker_id", "cut_goal_checker");
  progress_checker_ = declare_parameter<std::string>("follow_progress_checker_id", "progress_checker");
  require_nav2_lifecycle_ = declare_parameter("require_nav2_lifecycle", true);
  const auto nav_ready_service =
      declare_parameter<std::string>("nav2_readiness_service", "lifecycle_manager_navigation/is_active");
  const auto positive = [this](const std::string& key, double initial, bool allow_zero = false) {
    const auto value = declare_parameter(key, initial);
    if (!std::isfinite(value) || (allow_zero ? value < 0 : value <= 0)) {
      throw std::invalid_argument(key + " has an invalid value");
    }
    return value;
  };
  action_ready_timeout_ = positive("action_ready_timeout_seconds", 15.0);
  dock_approach_distance_ = positive("dock_approach_distance", 1.0);
  dock_contact_search_distance_ = positive("dock_contact_search_distance", 0.12, true);
  if (dock_contact_search_distance_ > 100.0)
    throw std::invalid_argument("dock_contact_search_distance exceeds the 100 metre legacy setting range");
  undock_distance_ = declare_parameter("undock_distance", -1.0);
  undock_angled_distance_ = positive("undock_angled_distance", 0.0, true);
  undock_angle_ = declare_parameter("undock_angle_degrees", 0.0) * std::numbers::pi / 180.0;
  if (!std::isfinite(undock_distance_) || (undock_distance_ < 0 && undock_distance_ != -1.0) ||
      undock_distance_ > 100.0 || undock_angled_distance_ > 100.0 || !std::isfinite(undock_angle_) ||
      std::abs(undock_angle_) > std::numbers::pi / 2.) {
    throw std::invalid_argument("Invalid undock geometry");
  }
  fixed_undock_angle_ = declare_parameter("undock_fixed_angle", true);
  curved_undock_ = declare_parameter("undock_use_curve", true);
  dock_wait_seconds_ = positive("docking_waiting_time", 0.0, true);
  undock_wait_seconds_ = positive("undocking_waiting_time", 0.0, true);
  gps_convergence_seconds_ = positive("gps_wait_time", 0.0, true);
  gps_timeout_ = positive("gps_timeout", 0.0, true);
  max_position_accuracy_ = positive("max_position_accuracy", 0.2);
  docking_extra_time_ = positive("docking_extra_time", 0.0, true);
  manual_pause_mowing_ = declare_parameter("manual_pause_mowing", false);
  randomize_mow_motor_direction_ = declare_parameter("randomize_mow_motor_direction", false);
  add_fake_obstacle_ = declare_parameter("add_fake_obstacle", false);
  const auto approach_attempts = declare_parameter("max_first_point_attempts", 3);
  if (gps_timeout_ > 60.0 || max_position_accuracy_ < 0.01 || max_position_accuracy_ > 1.0 ||
      docking_extra_time_ > 1.0 || approach_attempts < 1 || approach_attempts > 10) {
    throw std::invalid_argument("Invalid legacy mission settings");
  }
  max_first_point_attempts_ = static_cast<unsigned>(approach_attempts);
  redock_enabled_ = declare_parameter("docking_redock", false);
  rain_mode_ = declare_parameter("rain_mode", 0);
  if (rain_mode_ < 0 || rain_mode_ > 3) throw std::invalid_argument("Invalid rain mode");
  mow_angle_absolute_ = declare_parameter("mow_angle_offset_is_absolute", false);
  settle_seconds_ = positive("dock_settle_seconds", 2.0);
  const auto retry_limit = declare_parameter("dock_retry_limit", 2);
  if (retry_limit < 0 || retry_limit > 50) throw std::invalid_argument("Invalid dock retry count");
  dock_retry_limit_ = static_cast<unsigned>(retry_limit);
  spinup_rpm_ = positive("blade_confirmed_rpm", 700);
  spinup_seconds_ = positive("blade_spinup_seconds", 8);
  max_cut_speed_ = positive("max_cut_speed", 0.5);
  corridor_ = positive("tracking_corridor", 0.13);
  endpoint_tolerance_ = positive("endpoint_tolerance", 0.12);
  drive_limit_ = positive("max_drive_speed", 0.75);
  turn_limit_ = positive("max_turn_speed", 1.5);
  sample_spacing_ = positive("recording_sample_spacing", 0.2);
  battery_ready_seconds_ = positive("charge_ready_seconds", 30);
  rain_debounce_seconds_ = positive("rain_debounce_seconds", 10, true);
  rain_delay_seconds_ = positive("rain_delay_seconds", 900, true);
  mow_angle_increment_ = declare_parameter("mow_angle_increment_degrees", 0.0) * std::numbers::pi / 180.;
  if (!std::isfinite(mow_angle_increment_)) throw std::invalid_argument("Mowing angle increment must be finite");
  coverage_settings_.cut_width = positive("cut_width", 0.22);
  coverage_settings_.clearance_radius = positive("clearance_radius", 0.38);
  coverage_settings_.tracking_margin = std::max(corridor_, endpoint_tolerance_);
  coverage_settings_.distance = positive("mowing_distance", 0.18);
  coverage_settings_.outer_offset = declare_parameter("outline_offset", 0.0);
  coverage_settings_.angle = declare_parameter("mow_angle_degrees", 0.0) * std::numbers::pi / 180.;
  coverage_settings_.min_turn_radius = positive("min_turn_radius", 0.0, true);
  coverage_settings_.allow_reverse = declare_parameter("allow_reverse", false);
  reverse_undock_ = declare_parameter("allow_reverse_undock", true);
  coverage_settings_.allow_pivot = declare_parameter("allow_pivot", true);
  coverage_settings_.skip_area_outline = declare_parameter("skip_area_outline", false);
  coverage_settings_.skip_obstacle_outlines = declare_parameter("skip_obstacle_outlines", false);
  coverage_settings_.skip_fill = declare_parameter("skip_fill", false);
  const auto fill = declare_parameter<std::string>("fill", "linear");
  if (fill != "linear" && fill != "concentric") throw std::invalid_argument("Unsupported fill pattern");
  coverage_settings_.fill_type = fill == "linear" ? Coverage::Goal::FILL_LINEAR : Coverage::Goal::FILL_CONCENTRIC;
  const auto count = declare_parameter("outline_count", 1);
  const auto overlap = declare_parameter("outline_overlap_count", 0);
  if (!std::isfinite(coverage_settings_.outer_offset) || coverage_settings_.outer_offset < -1.0 ||
      coverage_settings_.outer_offset > 100.0 || !std::isfinite(coverage_settings_.angle) || count < 0 || count > 255 ||
      overlap < 0 || overlap > count) {
    throw std::invalid_argument("Invalid coverage settings");
  }
  coverage_settings_.outline_count = static_cast<std::uint8_t>(count);
  coverage_settings_.outline_overlap_count = static_cast<std::uint8_t>(overlap);

  try {
    const bool native_checkpoint = std::filesystem::exists(checkpoint_path_);
    checkpoint_ = read_checkpoint(checkpoint_path_);
    const auto legacy_marker = std::filesystem::path(checkpoint_path_.string() + ".legacy.json");
    const auto legacy_bag = checkpoint_path_.parent_path() / "checkpoint.bag";
    if (!native_checkpoint && (std::filesystem::exists(legacy_marker) || std::filesystem::exists(legacy_bag))) {
      checkpoint_.job_id = "legacy-checkpoint";
      checkpoint_.plan_id = "legacy:unverified";
      if (std::filesystem::exists(legacy_marker)) {
        try {
          std::ifstream input(legacy_marker);
          const auto legacy = Json::parse(input);
          if (legacy.at("format") != 1 || legacy.at("verified") != false) {
            throw std::invalid_argument("Unsupported legacy checkpoint marker");
          }
          const auto index_field = [&](const char* key) {
            const auto index = legacy.at(key).get<std::int64_t>();
            if (index < 0 || index > std::numeric_limits<std::uint32_t>::max()) {
              throw std::invalid_argument("Invalid legacy checkpoint index");
            }
            return static_cast<std::size_t>(index);
          };
          const auto area = index_field("area_index");
          const auto path = index_field("path_index");
          const auto sample = index_field("progress_index");
          const auto angle = legacy.at("angle_increment_sum").get<double>();
          if (!std::isfinite(angle)) throw std::invalid_argument("Invalid legacy mowing angle");
          const auto job = legacy.at("job_id").get<std::string>();
          if (!job.empty()) checkpoint_.job_id = job;
          if (job.empty() && area == 0 && path == 0 && sample == 0 && legacy.contains("plan_digest") &&
              legacy.at("plan_digest").get<std::string>().empty()) {
            checkpoint_.job_id.clear();
            checkpoint_.plan_id.clear();
          }
          checkpoint_.segment = path;
          checkpoint_.confirmed = sample;
          checkpoint_.angle_offset = std::remainder(angle, 360.) * std::numbers::pi / 180.;
        } catch (const std::exception& error) {
          RCLCPP_WARN(get_logger(), "Preserving unreadable legacy checkpoint marker: %s", error.what());
        }
      }
      write_checkpoint(checkpoint_path_, checkpoint_);
    }
    if (checkpoint_.plan_id == "legacy:unverified") {
      reason_ = "LEGACY_PLAN_UNVERIFIED";
      detail_ = "Choose an active area to restart, or discard the imported job.";
    }
    receipts_ = std::make_unique<Receipts>(checkpoint_path_.string() + ".receipts.sqlite3");
    recovery_action_ = checkpoint_.pending_action;
    restart_required_ = !checkpoint_.job_id.empty() && checkpoint_.digest.empty() &&
                        (checkpoint_.segment || checkpoint_.confirmed || !checkpoint_.plan_id.empty());
  } catch (const std::exception& error) {
    storage_ok_ = false;
    reason_ = "CHECKPOINT_UNAVAILABLE";
    detail_ = error.what();
    checkpoint_.emergency_latched = true;
  }
  state_ = checkpoint_.emergency_latched
               ? State::Emergency
               : (!checkpoint_.job_id.empty() || !recovery_action_.empty() ? State::Paused : State::Ready);
  if (reason_.empty()) {
    if (state_ == State::Emergency) reason_ = "EMERGENCY_LATCH_RESTORED";
    if (state_ == State::Paused) reason_ = "MISSION_RESTARTED";
  }
  const auto passive_plugins =
      declare_parameter<std::vector<std::string>>("passive_plugins", {"openmower_mission/IdleInspection"});
  graph_ = std::make_unique<Graph>(chart_path, state_, passive_plugins);
  graph_state_id_ = name(state_);
  idle_entry_pending_ = state_ == State::Ready;
  has_idle_extension_ = graph_->machine()->get_transitions().at("Ready").contains("idle_entered");

  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  const auto sensor = rclcpp::SensorDataQoS().keep_last(1);
  state_pub_ = create_publisher<Snapshot>("mission/state", latched);
  event_pub_ = create_publisher<Snapshot>("mission/transitions", rclcpp::QoS(128).reliable());
  recording_pub_ = create_publisher<nav_msgs::msg::Path>("mission/recording_path", latched);
  gnss_pub_ = create_publisher<std_msgs::msg::Bool>("localization/use_gnss", latched);
  dock_reference_pub_ = create_publisher<Pose>("localization/dock_reference", latched);
  outline_approach_pub_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("mission/outline_approach", rclcpp::QoS(1).reliable());
  outline_approach_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "mission/outline_approach_applied", rclcpp::QoS(1).reliable(),
      [this](const geometry_msgs::msg::PoseStamped& applied) {
        if (outline_requested_after_ && applied.header.frame_id == "map" &&
            rclcpp::Time(applied.header.stamp) >= *outline_requested_after_ &&
            fresh(applied.header.stamp, Clock::now(), 0.6)) {
          outline_approach_applied_ = true;
        }
      });
  plan_pub_ = create_publisher<std_msgs::msg::String>("mission/active_plan", latched);
  std_msgs::msg::Bool gnss;
  gnss.data = true;
  gnss_pub_->publish(gnss);
  actuator_pub_ = create_publisher<Actuator>("hardware/command", rclcpp::QoS(1).reliable());
  hardware_sub_ = create_subscription<Hardware>("hardware/status", sensor,
                                                [this](Hardware::ConstSharedPtr status) { receive_hardware(*status); });
  localization_sub_ =
      create_subscription<Localization>("localization/status", sensor, [this](Localization::ConstSharedPtr status) {
        if (localization_ && rclcpp::Time(status->header.stamp) <= rclcpp::Time(localization_->header.stamp)) return;
        localization_ = *status;
        localization_received_ = Clock::now();
      });
  pose_sub_ = create_subscription<Pose>("localization/pose", sensor, [this](Pose::ConstSharedPtr pose) {
    if (pose->header.frame_id == "map" && valid_pose(pose->pose.pose) &&
        (!pose_ || rclcpp::Time(pose->header.stamp) > rclcpp::Time(pose_->header.stamp))) {
      pose_ = *pose;
      pose_received_ = Clock::now();
    }
  });
  nav_sub_ = create_subscription<Velocity>("cmd_vel", sensor, [this](Velocity::ConstSharedPtr velocity) {
    receive_velocity(*velocity, VelocitySource::Navigation);
  });
  if (perimeter_signal_ != 0) {
    perimeter_sub_ = create_subscription<Velocity>(
        "perimeter/cmd_vel", sensor,
        [this](Velocity::ConstSharedPtr velocity) { receive_velocity(*velocity, VelocitySource::Perimeter); });
  }
  manual_sub_ = create_subscription<Velocity>("cmd_vel_manual", sensor, [this](Velocity::ConstSharedPtr velocity) {
    receive_velocity(*velocity, VelocitySource::Manual);
  });
  recovery_velocity_sub_ = create_subscription<Velocity>(
      "cmd_vel_recovery", sensor,
      [this](Velocity::ConstSharedPtr velocity) { receive_velocity(*velocity, VelocitySource::Recovery); });
  command_srv_ = create_service<Control>(
      "mission/command", [this](const std::shared_ptr<Control::Request> request,
                                std::shared_ptr<Control::Response> response) { handle(*request, *response); });
  inspect_srv_ = create_service<Inspect>(
      "mission/get_state", [this](const std::shared_ptr<Inspect::Request>,
                                  std::shared_ptr<Inspect::Response> response) { response->state = snapshot(); });
  map_client_ = create_client<GetMap>("map/get");
  if (require_nav2_lifecycle_) nav_ready_client_ = create_client<std_srvs::srv::Trigger>(nav_ready_service);
  save_client_ = create_client<SaveMap>("map/save");
  ack_client_ = create_client<Acknowledge>("hardware/acknowledge");
  auto before_send = [this](const std::string& action, const rclcpp_action::GoalUUID& id) {
    constexpr char hex[] = "0123456789abcdef";
    std::string uuid;
    for (auto byte : id) {
      uuid.push_back(hex[byte >> 4]);
      uuid.push_back(hex[byte & 15]);
    }
    checkpoint_.pending_action = action + ":" + uuid;
    if (!persist()) {
      checkpoint_.pending_action.clear();
      throw std::runtime_error("Cannot record action ownership before sending the goal.");
    }
  };
  coverage_client_ = journaled_client<Coverage>(*this, coverage_action_, before_send);
  follow_client_ = journaled_client<Follow>(*this, follow_action_, before_send);
  navigate_client_ = journaled_client<Navigate>(*this, navigate_action_, before_send);
  backup_client_ = journaled_client<BackUp>(*this, backup_action_, before_send);
  spin_client_ = journaled_client<Spin>(*this, spin_action_, before_send);
  forward_client_ = journaled_client<DriveOnHeading>(*this, forward_action_, before_send);
  if (perimeter_signal_ != 0 || recovery_action_.starts_with(perimeter_action_ + ":")) {
    perimeter_client_ = journaled_client<Follow>(*this, perimeter_action_, before_send);
  }
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
  timer_ = create_wall_timer(40ms, [this] {
    try {
      tick();
    } catch (const std::exception& error) {
      if (!chart_failed_) pause("MISSION_INTERNAL_ERROR", error.what());
    }
  });
  publish_state();
}

MissionNode::~MissionNode() = default;

void MissionNode::attach_viewer() {
  // The viewer owns its node. Use the viewer's independent node so it does not
  // create a shared_ptr cycle back to the mission.
  if (declare_parameter("publish_yasmin_viewer", true)) {
    viewer_ = std::make_shared<yasmin_viewer::YasminViewerPub>(graph_->machine(), graph_->machine()->get_name());
  }
  initialize_live_tuning();
}

bool MissionNode::fresh(const builtin_interfaces::msg::Time& stamp, Clock::time_point received, double seconds) const {
  if (received == Clock::time_point{} || Clock::now() - received > std::chrono::duration<double>(seconds)) return false;
  const double age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
  return age >= -0.10 && age <= seconds && (stamp.sec != 0 || stamp.nanosec != 0);
}

bool MissionNode::hardware_fresh() const {
  return hardware_ && hardware_->online && !hardware_->session_id.empty() &&
         fresh(hardware_->header.stamp, hardware_received_, 3.0);
}

bool MissionNode::pose_fresh() const {
  return pose_ && fresh(pose_->header.stamp, pose_received_, 1.0);
}

bool MissionNode::blade_running() const {
  return blade_running_issue().empty();
}

std::string_view MissionNode::blade_running_issue() const {
  if (!hardware_fresh() || !fresh(hardware_->header.stamp, hardware_received_, 0.5) ||
      !hardware_->blade_feedback_valid || !std::isfinite(hardware_->blade_rpm)) {
    return "Blade RPM feedback was missing or stale. Check the hardware link and the blade controller.";
  }
  if (blade_power_request_ == 0 || hardware_->blade_request_id != blade_power_request_ ||
      hardware_->blade_request_state != Hardware::BLADE_POWER_SENT) {
    return "The hardware did not confirm the active blade request. Check permit and hardware status delivery.";
  }
  if (!hardware_->blade_rpm_after_power) {
    return "There was no RPM measurement after this blade request was sent.";
  }
  if (std::abs(hardware_->blade_rpm) < spinup_rpm_) {
    return "Measured blade motion fell below the configured RPM threshold.";
  }
  return {};
}

bool MissionNode::blade_stopped() const {
  return hardware_fresh() && fresh(hardware_->header.stamp, hardware_received_, 0.5) &&
         hardware_->blade_feedback_valid && std::isfinite(hardware_->blade_rpm) && std::abs(hardware_->blade_rpm) <= 5.;
}

bool MissionNode::blade_off_motion_ready() const {
  if (checkpoint_.blade_rest_required) return false;
  const bool measured = hardware_fresh() && fresh(hardware_->header.stamp, hardware_received_, 0.5) &&
                        hardware_->blade_feedback_valid && std::isfinite(hardware_->blade_rpm);
  return !measured || blade_stopped();
}

bool MissionNode::blade_status_matches(std::uint64_t request, std::uint8_t evidence) const {
  return request != 0 && hardware_fresh() && fresh(hardware_->header.stamp, hardware_received_, 0.5) &&
         hardware_->blade_request_id == request && hardware_->blade_request_state == evidence &&
         hardware_->blade_feedback_valid && std::isfinite(hardware_->blade_rpm);
}

bool MissionNode::advance_blade_rest_clear() {
  if (!blade_rest_clear_ || !storage_ok_ || checkpoint_write_.valid()) return true;
  auto& clear = *blade_rest_clear_;
  if (!clear.feedback_after) {
    if (!hardware_ || hardware_->session_id.empty() || blade_rest_request_ == 0) return true;
    clear.session = hardware_->session_id;
    clear.request = blade_rest_request_;
  }
  const bool rest_confirmed = hardware_ && hardware_->session_id == clear.session && blade_rest_request_ == clear.request &&
                              blade_status_matches(clear.request, Hardware::BLADE_REST_CONFIRMED) && blade_stopped();
  if (!clear.feedback_after && !rest_confirmed) return true;

  // Keep the old rest request active through the write. A post-write status
  // from that request must still confirm rest before any permit can rearm.
  if (clear.feedback_after && rest_confirmed) {
    if (rclcpp::Time(hardware_->header.stamp, get_clock()->get_clock_type()) <= *clear.feedback_after) return true;
    checkpoint_.blade_rest_required = false;
    blade_rest_request_ = 0;
    blade_rest_clear_.reset();
    return true;
  }

  // Restore the required bit if feedback no longer confirms a committed clear.
  if (persist_async(rest_confirmed ? CheckpointWrite::ClearBladeRest : CheckpointWrite::Current)) return true;
  pause("CHECKPOINT_UNAVAILABLE", "Could not queue the blade-rest checkpoint.");
  return false;
}

Clock::duration MissionNode::blade_rest_timeout() const {
  const auto hold = checkpoint_.blade_rest_required && hardware_ ?
      std::chrono::milliseconds(hardware_->blade_rest_hold_ms) : 0ms;
  return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(spinup_seconds_) + hold);
}

bool MissionNode::blade_direction_waiting() const {
  return blade_spinup_ && blade_status_matches(blade_power_request_, Hardware::BLADE_DIRECTION_WAIT);
}

bool MissionNode::blade_spinup_confirmed() const {
  return !wait_for_blade_stop_ && (!blade_reverse_ || hardware_->blade_reversible) && blade_running();
}

std::string_view MissionNode::blade_spinup_fault() {
  const auto current = Clock::now();
  auto& startup = *blade_spinup_;
  startup.direction_wait_observed |= blade_direction_waiting();
  if (startup.powered == Clock::time_point{} &&
      blade_status_matches(blade_power_request_, Hardware::BLADE_POWER_SENT)) {
    startup.powered = current;
  }
  if (startup.powered != Clock::time_point{}) {
    const auto powered_seconds = std::chrono::duration<double>(current - startup.powered).count();
    return powered_seconds >= spinup_seconds_ ? "BLADE_SPINUP_TIMEOUT" : "";
  }
  // The V2 watchdog horizon is 14 seconds. Allow delivery of a later
  // fresh RPM sample without extending an already started powered interval.
  if (startup.direction_wait_observed) {
    return current - startup.started >= 16s ? "BLADE_DIRECTION_WAIT_TIMEOUT" : "";
  }
  const auto timeout = wait_for_blade_stop_ ? blade_rest_timeout() :
      std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(spinup_seconds_));
  if (current - startup.started < timeout) return "";
  return wait_for_blade_stop_ ? "BLADE_REST_UNCONFIRMED" : "BLADE_SPINUP_FEEDBACK_UNAVAILABLE";
}

void MissionNode::choose_blade_direction(bool new_job, bool manual) {
  if (new_job) job_blade_reverse_.reset();
  if (manual || !job_blade_reverse_) {
    const bool direction =
        randomize_mow_motor_direction_ && hardware_->blade_reversible &&
        (last_powered_blade_direction_ ? !*last_powered_blade_direction_ : (std::random_device{}() & 1U) != 0);
    if (!manual) job_blade_reverse_ = direction;
    blade_reverse_ = direction;
  } else {
    blade_reverse_ = *job_blade_reverse_;
  }
  wait_for_blade_stop_ = last_powered_blade_direction_.value_or(false) != blade_reverse_ ||
                         (randomize_mow_motor_direction_ && !last_powered_blade_direction_);
}

Conditions MissionNode::conditions() const {
  const bool hardware = hardware_fresh();
  const bool location = localization_ && fresh(localization_->header.stamp, localization_received_, 1.0);
  Conditions c;
  c.hardware_fresh = hardware && hardware_->emergency_known;
  c.emergency_clear =
      c.hardware_fresh && !hardware_->emergency_active && (state_ == State::Emergency || !hardware_->emergency_latched);
  c.drive_ready = hardware && hardware_->drive_ready;
  c.navigation_ready = navigation_ready();
  c.dock_contact = hardware && hardware_->dock_contact;
  if (location && localization_->position_valid && pose_fresh()) {
    const auto accuracy = localization_->position_accuracy;
    if (accuracy == -1.0) {
      // Older pose producers have no explicit receiver metric. Require a
      // nonzero, finite horizontal confidence estimate from their fresh pose.
      const auto& covariance = pose_->pose.covariance;
      const auto variance = std::max(covariance[0], covariance[7]);
      c.position_ready = std::isfinite(covariance[0]) && std::isfinite(covariance[7]) && covariance[0] >= 0.0 &&
                         covariance[7] >= 0.0 && variance > 0.0 &&
                         variance <= max_position_accuracy_ * max_position_accuracy_;
    } else {
      c.position_ready = std::isfinite(accuracy) && accuracy > 0.0 && accuracy <= max_position_accuracy_;
    }
  }
  c.heading_ready = location && pose_fresh() && localization_->heading_valid;
  c.odometry_ready = location && localization_->odometry_valid && pose_fresh();
  const bool map_fresh = map_observed_ != Clock::time_point{} && Clock::now() - map_observed_ <= 5s;
  c.map_available = map_fresh && !map_.revision().empty();
  c.has_dock = map_fresh && map_.dock().has_value();
  c.has_area = map_fresh && !map_.areas().empty();
  c.mower_enabled = get_parameter("enable_mower").as_bool();
  c.blade_feedback = hardware && hardware_->blade_power_available && fresh(hardware_->header.stamp, hardware_received_, 0.5) &&
                     hardware_->blade_feedback_valid && std::isfinite(hardware_->blade_rpm);
  c.has_job = !checkpoint_.job_id.empty();
  c.job_area_current = map_fresh && !checkpoint_.map_revision.empty() &&
                       checkpoint_.map_revision == map_.revision() &&
                       std::ranges::find(map_.areas(), checkpoint_.area_id) != map_.areas().end();
  c.resumable = !restart_required_ && (checkpoint_.map_revision.empty() || checkpoint_.map_revision == map_.revision());
  c.has_segment = !checkpoint_.digest.empty() && checkpoint_.segment < segments_.size();
  c.goal_idle = !goal_ && !cut_result_observation_ && recovery_action_.empty();
  c.return_pending = auto_return_;
  c.writing = ack_pending_ || ack_confirm_after_ || recording_pending_ || pending_skip_.has_value() || graph_trip_pending_ ||
              (has_idle_extension_ && idle_entry_pending_ && state_ == State::Ready);
  c.storage_ok = storage_ok_;
  c.rain_hold = rain_hold_;
  c.power_hold = hardware && (hardware_->battery_low || hardware_->motor_hot);
  c.redocking = redocking_;
  c.manual_mowing = manual_mowing_;
  c.manual_pause = manual_pause_mowing_;
  if (state_ == State::Recording && recording_) {
    c.legacy_recording = recording_->legacy;
    c.recording_collecting = recording_->collecting;
    c.recording_automatic = recording_->automatic;
    c.recording_polygon = recording_->type != "dock";
    c.recording_polygon_ready =
        !recording_->area_id.empty() || (c.recording_polygon && recording_->samples.size() >= 3);
  }
  c.manual_input = state_ == State::Recording && recording_ && recording_->neutral_seen && manual_velocity_ &&
                   fresh(manual_velocity_->header.stamp, manual_received_, 0.2) &&
                   (manual_velocity_->twist.linear.x != 0. || manual_velocity_->twist.angular.z != 0.);

  c.test = test_;
  const auto index = test_ ? test_segment_ : checkpoint_.segment;
  c.cut_segment = index < segments_.size() && segments_[index].kind == Segment::CUT;
  return c;
}

void MissionNode::publish_outputs(bool inhibit) {
  if (!inhibit && !advance_blade_rest_clear()) return;
  if (!hardware_ || hardware_->session_id.empty()) return;
  Actuator output;
  output.header.stamp = now();
  output.header.frame_id = "base_link";
  output.session_id = hardware_->session_id;
  output.sequence = ++sequence_;
  const auto c = conditions();
  const bool safe = !inhibit && storage_ok_ && !blade_rest_clear_ && state_ != State::Emergency &&
                    c.hardware_fresh && c.emergency_clear &&
                    recovery_action_.empty() && !cut_result_observation_ &&
                    (!goal_ || (!goal_->cancelling && !goal_->result_overdue));
  if (safe && c.drive_ready) {
    if (wait_for_blade_stop_ && blade_stopped() && blade_off_motion_ready()) wait_for_blade_stop_ = false;
    const bool blade_direction_ok = !wait_for_blade_stop_ && (!blade_reverse_ || hardware_->blade_reversible);
    const bool local_motion = state_ == State::DockApproach || state_ == State::Undocking;
    const bool departure_ready = state_ != State::Undocking || redocking_ || undock_motion_permitted_ || c.heading_ready;
    const bool location_ok = local_motion ? c.odometry_ready && !localization_->gnss_enabled && departure_ready
                                         : c.position_ready && c.heading_ready;
    const bool manual = state_ == State::Recording && recording_ && !recording_pending_ && recording_->neutral_seen;
    const bool job_held = c.manual_pause && is_job_state(state_) && !test_ && !redocking_;
    const bool contact_fresh =
        state_ != State::DockApproach || !c.dock_contact || fresh(hardware_->header.stamp, hardware_received_, 0.5);
    const bool recovery_safe =
        (!is_recovery_state(state_) && !(goal_ && goal_->alignment)) ||
        (c.odometry_ready && !c.dock_contact && (blade_stopped() || (test_ && !c.blade_feedback)));
    const bool blade_allows_navigation = state_ == State::Cutting ? blade_running() : blade_off_motion_ready();
    const bool navigation = c.navigation_ready && location_ok && !job_held && contact_fresh && recovery_safe &&
                            is_navigation_state(state_) && goal_ && goal_->accepted && goal_->owner == state_ &&
                            goal_->terminal_since == Clock::time_point{} && fix_lost_since_ == Clock::time_point{} && blade_allows_navigation;
    const bool manual_blade = blade_direction_ok && manual && manual_mowing_ && c.manual_input && !c.dock_contact &&
                              c.position_ready && c.heading_ready && c.mower_enabled && c.blade_feedback &&
                              !c.rain_hold && !c.power_hold && (!manual_blade_confirmed_ || blade_running());
    if (manual && c.manual_input &&
        (manual_mowing_ ? manual_blade && manual_blade_confirmed_ && blade_running() : blade_off_motion_ready())) {
      output.enable_drive = true;
      output.twist = manual_velocity_->twist;
    } else if (navigation && nav_velocity_ && fresh(nav_velocity_->header.stamp, nav_received_, 0.2)) {
      output.enable_drive = true;
      output.twist = nav_velocity_->twist;
      if (state_ == State::DockApproach && c.dock_contact &&
          (output.twist.linear.x <= 0.0 || output.twist.linear.x > 0.12 || std::abs(output.twist.angular.z) > 0.2)) {
        output.enable_drive = false;
        output.twist = geometry_msgs::msg::Twist{};
      }
    }
    output.enable_blade = manual_blade || (blade_direction_ok && c.mower_enabled && !c.manual_pause && !test_ &&
                                           fix_lost_since_ == Clock::time_point{} && c.position_ready &&
                                           c.heading_ready && c.blade_feedback && !c.rain_hold && !c.power_hold &&
                                           (state_ == State::SpinUp || (state_ == State::Cutting && blade_running())));
  }
  if (output.enable_blade) {
    // Journal the requirement before permitting power, including manual mowing.
    if (!checkpoint_.blade_rest_required) {
      checkpoint_.blade_rest_required = true;
      if (!persist()) return;
    }
    blade_rest_request_ = 0;
    if (blade_power_request_ == 0) blade_power_request_ = output.sequence;
    output.blade_request_id = blade_power_request_;
    output.reverse_blade = blade_reverse_;
  } else {
    blade_power_request_ = 0;
    if (storage_ok_) {
      if (!checkpoint_.blade_rest_required && !blade_off_motion_ready()) {
        checkpoint_.blade_rest_required = true;
        if (!persist()) return;
      }
      if (checkpoint_.blade_rest_required) {
        if (blade_rest_request_ == 0) blade_rest_request_ = output.sequence;
        output.blade_request_id = blade_rest_request_;
        if (!inhibit && !blade_rest_clear_ && blade_status_matches(blade_rest_request_, Hardware::BLADE_REST_CONFIRMED) &&
            blade_stopped()) {
          blade_rest_clear_.emplace(BladeRestClear{hardware_->session_id, blade_rest_request_, std::nullopt});
          if (!advance_blade_rest_clear()) return;
        }
      }
    }
  }
  actuator_pub_->publish(output);
  // The initial permit needs heading evidence. After departure begins, the
  // local trajectory continues when charging contact opens and GNSS is gated.
  if (state_ == State::Undocking && output.enable_drive &&
      (output.twist.linear.x != 0.0 || output.twist.angular.z != 0.0)) {
    undock_motion_permitted_ = true;
  }
}

void MissionNode::stop_manual_mowing(std::string code) {
  if (!manual_mowing_) return;
  manual_mowing_ = manual_blade_confirmed_ = false;
  blade_spinup_.reset();
  manual_velocity_.reset();
  if (recording_) recording_->neutral_seen = false;
  publish_outputs(true);
  const auto detail = code == "BLADE_DIRECTION_WAIT_TIMEOUT" || code == "BLADE_SPINUP_FEEDBACK_UNAVAILABLE" ||
                              code == "BLADE_SPINUP_TIMEOUT" || code == "BLADE_REST_UNCONFIRMED"
                          ? message_for(code)
                          : "Issue a separate command to start manual mowing again.";
  transition_to(state_, std::move(code), detail);
}

void MissionNode::publish_dock_reference() {
  const auto current = Clock::now();
  if (current - last_dock_reference_ < 500ms ||
      (state_ != State::Ready && state_ != State::Paused && state_ != State::Docked && state_ != State::Emergency) ||
      !hardware_fresh() || !hardware_->dock_contact || !hardware_->charging || !conditions().has_dock)
    return;
  Pose reference;
  reference.header.stamp = now();
  reference.header.frame_id = "map";
  reference.pose.pose = map_.dock()->station;
  reference.pose.covariance[0] = 0.0025;
  reference.pose.covariance[7] = 0.0025;
  reference.pose.covariance[35] = 0.0064;
  dock_reference_pub_->publish(reference);
  last_dock_reference_ = current;
}

MissionNode::Snapshot MissionNode::snapshot() const {
  Snapshot result;
  result.header.stamp = now();
  result.header.frame_id = "map";
  result.revision = revision_;
  result.state = state_ == State::Extension ? graph_state_id_ : std::string(name(state_));
  result.reason_code = reason_;
  result.detail = detail_;
  result.session_id = instance_id_;
  result.request_id = request_id_;
  result.blade_off_test = test_;
  result.angle_offset_radians = checkpoint_.angle_offset;
  result.job_id = checkpoint_.job_id;
  result.outing_sequence = outing_sequence_;
  result.outing_job_id = outing_job_id_;
  result.area_id = test_ ? test_area_id_ : checkpoint_.area_id;
  result.plan_id = test_ ? test_plan_id_ : checkpoint_.plan_id;
  result.segment_index = static_cast<std::uint32_t>(test_ ? test_segment_ : checkpoint_.segment);
  result.confirmed_index = static_cast<std::uint32_t>(test_ ? 0 : checkpoint_.confirmed);
  const auto area = std::ranges::find(map_.areas(), result.area_id);
  if (area != map_.areas().end() &&
      (is_job_state(state_) || (state_ == State::Paused && !checkpoint_.job_id.empty()))) {
    const auto index = std::distance(map_.areas().begin(), area);
    if (index <= std::numeric_limits<std::int16_t>::max()) result.current_area = static_cast<std::int16_t>(index);
  }
  result.recording_collecting = state_ == State::Recording && recording_ && recording_->collecting;
  result.recording_automatic = state_ == State::Recording && recording_ && recording_->automatic;
  if (!recovery_action_.empty())
    result.substate = "PreviousActionPending";
  else if (goal_ && goal_->cancelling)
    result.substate = "Cancelling";
  else if (goal_ && goal_->terminal_since != Clock::time_point{})
    result.substate = "WaitingForActionResult";
  else if (fix_lost_since_ != Clock::time_point{})
    result.substate = "WaitingForQualifiedFix";
  else if (ack_pending_ || ack_confirm_after_)
    result.substate = "AcknowledgementPending";
  else if (is_navigation_state(state_) && state_ != State::Cutting && !blade_off_motion_ready())
    result.substate = "WaitingForBladeRest";
  else if (blade_direction_waiting())
    result.substate = "WaitingForBladeDirection";
  else if (state_ == State::Recording && manual_mowing_)
    result.substate = manual_blade_confirmed_ ? "ManualMowing" : "ManualMowingSpinUp";
  else if (state_ == State::Recording && recording_)
    result.substate = recording_->type;
  else if (state_ == State::Docked)
    result.substate = hardware_fresh() && hardware_->charging ? "Charging" : "ContactOnly";
  const auto c = conditions();
  result.navigation_ready = c.navigation_ready;
  if (action_wait_since_ != Clock::time_point{}) {
    result.substate = "WaitingForActionServer";
    result.detail = "Waiting for the mission action server.";
  }
  if (!c.navigation_ready && (state_ == State::Ready || state_ == State::Docked ||
                              reason_ == "NAVIGATION_NOT_READY" || action_wait_since_ != Clock::time_point{})) {
    result.detail = navigation_detail();
  } else if (c.navigation_ready && state_ == State::Paused && reason_ == "NAVIGATION_NOT_READY" &&
             action_wait_since_ == Clock::time_point{}) {
    result.detail = "Nav2 readiness is confirmed. The mission remains paused.";
  }
  for (const auto command : commands) {
    const auto denied = rejection(state_, command, c);
    if (denied.empty())
      result.allowed_commands.emplace_back(name(command));
    else
      result.command_rejections.emplace_back(std::string(name(command)) + "=" + std::string(denied));
  }
  return result;
}

void MissionNode::publish_state(bool event, std::string_view completed_job) {
  auto value = snapshot();
  state_pub_->publish(value);
  if (event) {
    if (!completed_job.empty()) value.job_id = completed_job;
    event_pub_->publish(value);
    try {
      const auto history = checkpoint_path_.string() + ".events.jsonl";
      std::ofstream output(history, std::ios::app);
      output << Json{{"stamp_sec", value.header.stamp.sec},
                     {"stamp_nanosec", value.header.stamp.nanosec},
                     {"revision", value.revision},
                     {"session", instance_id_},
                     {"request_id", value.request_id},
                     {"state", value.state},
                     {"reason", value.reason_code},
                     {"job_id", value.job_id},
                     {"area_id", value.area_id},
                     {"plan_id", value.plan_id},
                     {"segment", value.segment_index},
                     {"confirmed", value.confirmed_index},
                     {"blade_off", value.blade_off_test}}
                    .dump()
             << '\n';
      output.close();
      if (!output) RCLCPP_WARN(get_logger(), "Could not append mission event history");
    } catch (const std::exception& error) {
      RCLCPP_WARN(get_logger(), "Could not append mission event: %s", error.what());
    }
  }
}

void MissionNode::transition_to(State next, std::string code, std::string detail, std::string_view completed_job) {
  if (state_ != next) {
    if (!(state_ == State::SpinUp && next == State::Cutting)) publish_outputs(true);
    idle_entry_pending_ = next == State::Ready && state_ != State::Extension;
    state_ = next;
    entered_ = Clock::now();
    action_wait_since_ = {};
    acquisition_since_ = {};
    dock_lost_since_ = {};
    if (next != State::Docked) redock_armed_ = false;
    if (next == State::Paused || next == State::Emergency || next == State::Ready || next == State::Recording)
      redocking_ = false;
    if (next != State::Recording) manual_mowing_ = manual_blade_confirmed_ = false;
    blade_spinup_.reset();
    if (next == State::SpinUp) blade_spinup_.emplace(BladeSpinUp{entered_});
    if (next != State::DockApproach) dock_contact_since_ = {};
    if (next == State::Planning || next == State::Paused || next == State::Ready || next == State::Emergency ||
        next == State::SpinUp || next == State::Transfer || next == State::NavigationTest) {
      approach_attempts_ = 0;
    }
    fix_lost_since_ = {};
    if (is_recovery_state(next)) recovery_start_.reset();
    if (next == State::Undocking) {
      undock_start_.reset();
      undock_end_.reset();
      undock_motion_permitted_ = false;
    }

    nav_velocity_.reset();
    first_charge_stamp_.reset();
    if (next != State::Cutting) {
      progress_.reset();
      tracking_observations_.clear();
      cut_result_observation_.reset();
    }
    if (next == State::Recording) {
      manual_velocity_.reset();
      manual_armed_after_ = now();
    }
  }
  if (test_ || next == State::Ready || next == State::Docked || next == State::Recording ||
      next == State::Emergency || code == "JOB_DISCARDED") {
    outing_sequence_ = 0;
    outing_job_id_.clear();
  } else if (!redocking_ && is_job_state(next) && !checkpoint_.job_id.empty() && outing_job_id_ != checkpoint_.job_id) {
    outing_sequence_ = revision_ + 1;
    outing_job_id_ = checkpoint_.job_id;
  }
  reason_ = std::move(code);
  detail_ = std::move(detail);
  publish_outline_approach();
  std_msgs::msg::Bool gnss;
  gnss.data = next != State::DockApproach && next != State::DockSettle && next != State::Undocking;
  gnss_pub_->publish(gnss);
  ++revision_;
  publish_state(true, completed_job);
}

void MissionNode::enter_graph_state(std::string id, std::string code, std::string detail,
                                    std::string_view completed_job) {
  const auto next = graph_->behavior(id);
  graph_state_id_ = std::move(id);
  transition_to(next.value_or(State::Extension), std::move(code), std::move(detail), completed_job);
}

void MissionNode::chart_fault(const std::string& detail) {
  if (chart_failed_) return;
  chart_failed_ = true;
  RCLCPP_ERROR(get_logger(), "Mission chart failed: %s", detail.c_str());
  if (state_ != State::Emergency) trip("MISSION_CHART_FAILED", detail);
}

void MissionNode::dispatch_outcome(std::string_view signal, std::string code, std::string detail,
                                   std::string_view completed_job) {
  if (signal.empty()) {
    transition_to(state_, std::move(code), std::move(detail), completed_job);
    return;
  }
  if (state_ == State::Extension && signal == "fault") {
    graph_->interrupt(signal);
    transition_to(state_, std::move(code), std::move(detail), completed_job);
    return;
  }
  // The only moving handoff that keeps the existing blade permit is the
  // qualified SpinUp -> Cutting edge. Its XML destination is validated.
  if (signal != "blade_confirmed") publish_outputs(true);
  try {
    auto target = graph_->dispatch(signal);
    if (!graph_->behavior(target)) {
      passive_origin_ = signal;
      passive_map_revision_ = map_.revision();
      if (signal == "idle_entered" || signal == "dock_lost" || signal == "recording_finished" ||
          signal == "recording_finished_with_job" || signal == "job_finished_idle") {
        auto_armed_ = auto_return_ = resume_after_charge_ = false;
      }
    }
    enter_graph_state(std::move(target), std::move(code), std::move(detail), completed_job);
  } catch (const std::exception& error) {
    chart_fault(error.what());
    throw;
  }
}

void MissionNode::observe_graph() {
  if (chart_failed_) return;
  try {
    while (auto id = graph_->take_transition()) {
      if (graph_trip_pending_) {
        if (*id == name(State::Emergency)) {
          graph_trip_pending_ = false;
          graph_state_id_ = *id;
          publish_state(false);
        }
        continue;
      }
      const auto target = graph_->behavior(*id);
      if (state_ == State::Extension && target) {
        if (!allowed_destination(passive_origin_, *target)) {
          throw std::logic_error("Passive state exited outside its authorization");
        }
        const auto c = conditions();
        const bool same_map = !passive_map_revision_.empty() && passive_map_revision_ == map_.revision() &&
                              Clock::now() - map_observed_ <= 5s;
        const bool dock_verified = same_map && c.hardware_fresh && c.dock_contact && hardware_->charging;
        const bool may_move = same_map && c.goal_idle && !c.writing && c.storage_ok && c.hardware_fresh &&
                              c.emergency_clear && c.drive_ready && c.navigation_ready && c.position_ready &&
                              c.heading_ready;
        const bool valid_job =
            test_ ? c.has_area && !segments_.empty() : c.has_job && c.resumable && c.mower_enabled && c.blade_feedback;
        const bool qualified_job = may_move && valid_job && !c.rain_hold && !c.power_hold && (test_ || !c.manual_pause);
        const bool ready_at_segment = qualified_job && segment_start_aligned();
        const bool qualified =
            *target == State::Ready || *target == State::Paused || (*target == State::Docked && dock_verified) ||
            (*target == State::DockTransit && may_move && c.has_dock) ||
            ((*target == State::Transit || *target == State::Planning) && qualified_job) ||
            (*target == State::SpinUp && ready_at_segment && c.has_segment && c.cut_segment && !test_) ||
            (*target == State::Transfer && ready_at_segment && c.has_segment && !c.cut_segment && !test_) ||
            (*target == State::NavigationTest && ready_at_segment && test_);
        if (!qualified) {
          graph_->interrupt("fault");
          transition_to(state_, "PASSIVE_STATE_GUARD_REJECTED", "Fresh prerequisites are required to resume.");
          continue;
        }
        passive_origin_.clear();
        passive_map_revision_.clear();
      }
      enter_graph_state(std::move(*id), "PASSIVE_STATE_OUTCOME", {});
    }
    if (state_ == State::Ready && idle_entry_pending_ && conditions().goal_idle) {
      idle_entry_pending_ = false;
      if (has_idle_extension_) dispatch_outcome("idle_entered", "IDLE_EXTENSION_STARTED");
    }
  } catch (const std::exception& error) {
    chart_fault(error.what());
  }
}

void MissionNode::advance(Event event, std::string code, std::string detail, std::string_view completed_job) {
  dispatch_outcome(outcome(state_, event, conditions()), std::move(code), std::move(detail), completed_job);
}

void MissionNode::checkpoint_write_failed(const std::exception& error) {
  storage_ok_ = false;
  RCLCPP_ERROR(get_logger(), "Mission checkpoint write failed: %s", error.what());
  publish_outputs(true);
}

bool MissionNode::finish_checkpoint_write() {
  if (checkpoint_write_.valid()) {
    try {
      checkpoint_write_.get();
      if (blade_rest_clear_) {
        if (checkpoint_write_kind_ == CheckpointWrite::ClearBladeRest) {
          // Also exclude the current sample if its stamp leads the mission clock.
          blade_rest_clear_->feedback_after =
              std::max(now(), rclcpp::Time(hardware_->header.stamp, get_clock()->get_clock_type()));
        } else {
          blade_rest_clear_->feedback_after.reset();
        }
      }
    } catch (const std::exception& error) {
      checkpoint_write_failed(error);
    }
  }
  return storage_ok_;
}

bool MissionNode::persist_async(CheckpointWrite kind) {
  if (!storage_ok_ || checkpoint_write_.valid()) return false;
  try {
    auto value = checkpoint_;
    if (kind == CheckpointWrite::ClearBladeRest) value.blade_rest_required = false;
    checkpoint_write_ = std::async(std::launch::async, [path = checkpoint_path_, value = std::move(value)] {
      write_checkpoint(path, value);
    });
    checkpoint_write_kind_ = kind;
    last_checkpoint_ = Clock::now();
    return true;
  } catch (const std::exception& error) {
    checkpoint_write_failed(error);
    return false;
  }
}

bool MissionNode::persist() {
  // A later safety transition must not be overwritten by a queued progress write.
  if (!finish_checkpoint_write()) return false;
  try {
    write_checkpoint(checkpoint_path_, checkpoint_);
    // A later sync write contains the still-required rest bit and supersedes the candidate clear.
    if (blade_rest_clear_) blade_rest_clear_->feedback_after.reset();
    last_checkpoint_ = Clock::now();
    return true;
  } catch (const std::exception& error) {
    checkpoint_write_failed(error);
    return false;
  }
}

void MissionNode::pause(std::string code, std::string detail) {
  publish_outputs(true);
  cancel_goal();
  if (!persist() && state_ != State::Emergency) {
    code = "CHECKPOINT_UNAVAILABLE";
    detail = message_for(code);
  }
  advance(Event::Fault, std::move(code), std::move(detail));
}

void MissionNode::trip(std::string code, std::string detail) {
  publish_outputs(true);
  auto_armed_ = auto_return_ = resume_after_charge_ = false;
  readiness_since_ = {};
  if (ack_request_id_) ack_client_->remove_pending_request(*ack_request_id_);
  ack_request_id_.reset();
  ack_pending_ = false;
  ack_confirm_after_.reset();
  checkpoint_.emergency_latched = true;
  persist();
  cancel_goal();
  graph_trip_pending_ = true;
  graph_->interrupt("hardware_trip");
  transition_to(State::Emergency, std::move(code), std::move(detail));
}

void MissionNode::receive_hardware(const Hardware& status) {
  const bool session_changed = hardware_ && hardware_->session_id != status.session_id;
  if (!session_changed && hardware_ && rclcpp::Time(status.header.stamp) <= rclcpp::Time(hardware_->header.stamp))
    return;
  const bool live_authority = is_job_state(state_) || is_dock_state(state_) || state_ == State::Recording ||
                              state_ == State::Extension || goal_ || auto_armed_ || auto_return_ ||
                              resume_after_charge_ || redock_armed_;
  const bool authority_lost = session_changed && live_authority && state_ != State::Emergency;
  if (authority_lost) publish_outputs(true);
  hardware_ = status;
  hardware_received_ = Clock::now();
  if (session_changed) blade_power_request_ = blade_rest_request_ = 0;
  if (blade_status_matches(blade_power_request_, Hardware::BLADE_POWER_SENT)) {
    last_powered_blade_direction_ = blade_reverse_;
  }
  if (state_ == State::Emergency && (ack_pending_ || ack_confirm_after_) &&
      (session_changed || !status.emergency_known || status.emergency_active)) {
    if (ack_request_id_) ack_client_->remove_pending_request(*ack_request_id_);
    ack_request_id_.reset();
    ack_pending_ = false;
    ack_confirm_after_.reset();
    transition_to(State::Emergency, "ACKNOWLEDGEMENT_EVIDENCE_LOST",
                  "Clear the emergency cause and acknowledge again.");
  }
  if (state_ != State::Emergency && (status.emergency_active || status.emergency_latched)) {
    trip("HARDWARE_EMERGENCY", status.emergency_reason);
  } else if (authority_lost) {
    // Movement authorized for the previous link cannot continue even if the
    // replacement immediately reports healthy inputs.
    trip("HARDWARE_SESSION_CHANGED", "The hardware command link changed after motion was authorized.");
  }
}

void MissionNode::receive_velocity(const Velocity& velocity, VelocitySource source) {
  const bool manual = source == VelocitySource::Manual;
  const bool perimeter = source == VelocitySource::Perimeter;
  const bool recovery = source == VelocitySource::Recovery;
  if (!manual && (!goal_ || goal_->source != source)) return;
  const auto stamp = rclcpp::Time(velocity.header.stamp, get_clock()->get_clock_type());
  const auto received = Clock::now();
  const double speed_ratio =
      std::max(std::abs(velocity.twist.linear.x) / drive_limit_, std::abs(velocity.twist.angular.z) / turn_limit_);
  const bool alignment = recovery && goal_->alignment;
  if ((!velocity.header.frame_id.empty() && velocity.header.frame_id != "base_link") ||
      !valid_velocity(velocity.twist) || !fresh(velocity.header.stamp, received, 0.2) || !std::isfinite(speed_ratio) ||
      ((manual || perimeter) && speed_ratio > 1.) ||
      (alignment && (velocity.twist.linear.x != 0. || std::abs(velocity.twist.angular.z) > .55)) ||
      (recovery && !alignment &&
       (std::abs(velocity.twist.linear.x) > .10 || velocity.twist.angular.z != 0. ||
        (state_ == State::RecoveryBackup && velocity.twist.linear.x > 0.) ||
        (state_ == State::RecoveryForward && velocity.twist.linear.x < 0.)))) {
    if (manual) {
      manual_velocity_.reset();
      stop_manual_mowing("MANUAL_INPUT_INVALID");
    } else {
      nav_velocity_.reset();
    }
    return;
  }
  if (manual) {
    if (state_ != State::Recording || !recording_ || stamp <= manual_armed_after_ ||
        (manual_velocity_ && stamp <= rclcpp::Time(manual_velocity_->header.stamp)))
      return;
    if (velocity.twist.linear.x == 0 && velocity.twist.angular.z == 0) {
      stop_manual_mowing("MANUAL_INPUT_RELEASED");
      recording_->neutral_seen = true;
    }
    if (!recording_->neutral_seen) return;
    manual_velocity_ = velocity;
    manual_received_ = received;
  } else if (goal_ && goal_->accepted && !goal_->cancelling && is_navigation_state(state_) &&
             stamp > nav_armed_after_ && (!nav_velocity_ || stamp > rclcpp::Time(nav_velocity_->header.stamp))) {
    nav_velocity_ = velocity;
    // RPP computes curvature before the calibrated physical speed envelope.
    // Scale both components together so a tight turn retains its radius and timestamp.
    if (speed_ratio > 1.) {
      nav_velocity_->twist.linear.x /= speed_ratio;
      nav_velocity_->twist.angular.z /= speed_ratio;
    }
    nav_received_ = received;
  }
}

bool MissionNode::navigation_ready() const {
  return !require_nav2_lifecycle_ || (navigation_active_ && Clock::now() - navigation_observed_ <= 2s);
}

std::string MissionNode::navigation_detail() const {
  // Doctor reads the fixed token at the end of the existing snapshot detail.
  std::pair<const char*, const char*> notice{"active_reply_expired", "The last active Nav2 lifecycle readiness reply expired"};
  if (!navigation_service_discovered_)
    notice = {"service_discovery", "Waiting to discover the Nav2 lifecycle readiness service"};
  else if (navigation_request_timed_out_)
    notice = {"request_timeout", "The Nav2 lifecycle readiness request timed out"};
  else if (navigation_observed_ == Clock::time_point{})
    notice = {"first_reply_pending", "Waiting for the first Nav2 lifecycle readiness reply"};
  else if (!navigation_active_)
    notice = {"inactive_reply", "The Nav2 lifecycle manager reported inactive managed nodes"};
  const auto& [token, detail] = notice;
  return std::string(detail) + " (" + nav_ready_client_->get_service_name() + "). [nav2:" + token + "]";
}

void MissionNode::poll_navigation() {
  if (!nav_ready_client_) return;
  const auto current = Clock::now();
  if (nav_ready_request_id_ && current - navigation_requested_ > 1s) {
    nav_ready_client_->remove_pending_request(*nav_ready_request_id_);
    nav_ready_request_id_.reset();
    navigation_request_timed_out_ = true;
  }
  if (nav_ready_request_id_ || current - navigation_requested_ < 500ms) return;
  navigation_service_discovered_ = nav_ready_client_->service_is_ready();
  if (!navigation_service_discovered_) return;
  navigation_requested_ = current;
  using Trigger = std_srvs::srv::Trigger;
  const auto sent = nav_ready_client_->async_send_request(std::make_shared<Trigger::Request>(),
                                                          [this](rclcpp::Client<Trigger>::SharedFuture future) {
                                                            nav_ready_request_id_.reset();
                                                            navigation_active_ = future.get()->success;
                                                            navigation_observed_ = Clock::now();
                                                            navigation_request_timed_out_ = false;
                                                          });
  nav_ready_request_id_ = sent.request_id;
}

void MissionNode::request_map() {
  const auto current = Clock::now();
  if (map_request_id_ && current - last_map_request_ > 5s) {
    map_client_->remove_pending_request(*map_request_id_);
    map_request_id_.reset();
  }
  if (map_request_id_ || current - last_map_request_ < 1s || !map_client_->service_is_ready()) return;
  last_map_request_ = current;
  const auto sent = map_client_->async_send_request(
      std::make_shared<GetMap::Request>(), [this, current](rclcpp::Client<GetMap>::SharedFuture future) {
        map_request_id_.reset();
        try {
          const auto response = future.get();
          if (!response->success) {
            map_observed_ = {};
            if (is_job_state(state_) || is_dock_state(state_)) pause("MAP_UNAVAILABLE", response->reason);
            return;
          }
          map_observed_ = Clock::now();
          map_observed_request_ = current;
          if (response->revision == map_.revision()) return;
          const auto previous = map_.revision();
          map_ = Map(response->revision, response->map_json, dock_approach_distance_);
          if (!previous.empty() && (is_job_state(state_) || is_dock_state(state_))) {
            restart_required_ = !checkpoint_.job_id.empty();
            pause("MAP_REVISION_CHANGED", "The map changed while the mission was running.");
          }
        } catch (const std::exception& error) {
          map_ = Map();
          map_observed_ = {};
          pause("MAP_INVALID", error.what());
        }
      });
  map_request_id_ = sent.request_id;
}

void MissionNode::acknowledge() {
  const auto before = now();
  ack_session_ = hardware_->session_id;
  ack_deadline_ = Clock::now() + 4s;
  if (!hardware_->emergency_latched) {
    ack_confirm_after_ = before;
    return;
  }
  if (!ack_client_->service_is_ready())
    throw std::runtime_error("The hardware acknowledgement service is unavailable.");
  auto request = std::make_shared<Acknowledge::Request>();
  request->session_id = ack_session_;
  ack_pending_ = true;
  try {
    const auto sent = ack_client_->async_send_request(
        request, [this, session = ack_session_](rclcpp::Client<Acknowledge>::SharedFuture future) {
          if (!ack_pending_ || state_ != State::Emergency || session != ack_session_) return;
          ack_request_id_.reset();
          ack_pending_ = false;
          const auto response = future.get();
          if (response->accepted) {
            ack_confirm_after_ = now();
            ack_deadline_ = Clock::now() + 4s;
          } else {
            transition_to(State::Emergency, "HARDWARE_ACKNOWLEDGEMENT_REJECTED", response->reason);
          }
        });
    ack_request_id_ = sent.request_id;
  } catch (...) {
    ack_pending_ = false;
    throw;
  }
}

void MissionNode::handle(const Control::Request& request, Control::Response& response) {
  response.revision = revision_;
  if (!valid_request_id(request.request_id) || request.argument.size() > 1024 || request.command.size() > 64) {
    response.reason_code = "INVALID_COMMAND_REQUEST";
    response.message = "Provide a unique printable request ID of at most 128 characters and a valid command.";
    return;
  }

  try {
    const auto fingerprint = digest(
        Json::array({request.command, request.argument, request.check_revision, request.expected_revision}).dump());
    if (!receipts_) throw std::runtime_error("Command receipt storage is unavailable");
    if (receipts_->get(request.request_id, fingerprint, revision_, response)) return;
    receipts_->reserve(request.request_id, fingerprint, revision_);
    try {
      const auto requested = parse_command(request.command);
      auto denied = request.check_revision && request.expected_revision != revision_
                        ? std::string_view("STALE_STATE_REVISION")
                        : rejection(state_, requested, conditions());
      if (denied.empty()) {
        const auto previous_revision = revision_;
        request_id_ = request.request_id;
        denied = command(requested, request.argument);
        if (!storage_ok_) throw std::runtime_error("Mission checkpoint could not be written");
        if (denied.empty()) {
          if (previous_revision == revision_) transition_to(state_, "COMMAND_ACCEPTED", {});
          response.accepted = true;
          response.reason_code = "ACCEPTED";
          response.message = "Command accepted.";
        }
      }
      if (!denied.empty()) {
        response.reason_code = denied;
        response.message = message_for(denied);
      }
    } catch (const std::exception& error) {
      response.reason_code = storage_ok_ ? "COMMAND_REJECTED" : "CHECKPOINT_UNAVAILABLE";
      response.message = error.what();
    }
    request_id_.clear();
    response.revision = revision_;
    receipts_->finish(request.request_id, response);
  } catch (const std::exception& error) {
    request_id_.clear();
    if (storage_ok_) {
      storage_ok_ = false;
      pause("COMMAND_RECEIPT_UNAVAILABLE", error.what());
    }
    response.accepted = false;
    response.revision = revision_;
    response.reason_code = "COMMAND_RECEIPT_UNAVAILABLE";
    response.message = "Check access to the mission data directory.";
  }
}

void MissionNode::reset_plan(Checkpoint& checkpoint) {
  checkpoint.plan_id.clear();
  checkpoint.provider.clear();
  checkpoint.provider_version.clear();
  checkpoint.digest.clear();
  checkpoint.segment_id.clear();
  checkpoint.sample_id.clear();
  checkpoint.segment = 0;
  checkpoint.confirmed = 0;
}

std::string_view MissionNode::start(Command action, const std::string& area) {
  const bool preview = action == Command::Test;
  auto candidate = checkpoint_;
  if (!preview && !candidate.job_id.empty() && !area.empty() && area != candidate.area_id) {
    throw std::invalid_argument("Restart the interrupted area explicitly before changing areas.");
  }
  const auto selected =
      !area.empty() ? area : (!preview && !candidate.area_id.empty() ? candidate.area_id : map_.areas().front());
  if (std::ranges::find(map_.areas(), selected) == map_.areas().end())
    throw std::invalid_argument("The requested mowing area is unavailable.");
  if (!preview) {
    if (candidate.job_id.empty()) {
      candidate.job_id = random_id();
      candidate.area_id = selected;
      candidate.map_revision = map_.revision();
      candidate.skipped = false;
      reset_plan(candidate);
    }
    const bool new_job = checkpoint_.job_id.empty();
    checkpoint_ = std::move(candidate);
    choose_blade_direction(new_job, false);
    if (!persist()) {
      pause("CHECKPOINT_UNAVAILABLE", "Cannot start a job without a durable checkpoint.");
      return "CHECKPOINT_UNAVAILABLE";
    }
  }
  // The checkpoint write can outlast the freshness window of the admission evidence.
  const auto current = conditions();
  if (const auto denied = rejection(state_, action, current); !denied.empty()) {
    if (!preview) {
      auto_armed_ = auto_return_ = resume_after_charge_ = false;
      readiness_since_ = {};
      test_ = false;
      advance(Event::Fault, std::string(denied), message_for(denied));
    }
    return denied;
  }

  segments_.clear();
  test_ = preview;
  test_area_id_ = preview ? selected : std::string{};
  test_plan_id_.clear();
  test_segment_ = 0;
  auto_armed_ = !preview && mode_ == "auto";
  resume_after_charge_ = !preview && mode_ != "manual";
  dock_retries_ = 0;
  dispatch_outcome(outcome(state_, action, current), preview ? "BLADE_OFF_TEST_STARTED" : "MOWING_AUTHORIZED");
  return {};
}

std::string_view MissionNode::command(Command action, const std::string& argument) {
  switch (action) {
    case Command::Start:
    case Command::Resume:
    case Command::Test: return start(action, argument);
    case Command::Acknowledge: acknowledge(); return {};
    case Command::Pause:
      if (state_ == State::Recording) {
        stop_manual_mowing("OPERATOR_PAUSE");
        return {};
      }
      auto_return_ = auto_armed_ = resume_after_charge_ = false;
      pause("OPERATOR_PAUSE", "Paused by the operator.");
      return {};
    case Command::Dock: {
      const auto signal = outcome(state_, action, conditions());
      auto_armed_ = resume_after_charge_ = false;
      dock_retries_ = 0;
      if (signal == "return_requested") {
        publish_outputs(true);
        cancel_goal();
        test_ = false;
        auto_return_ = true;
        if (!persist()) {
          auto_return_ = false;
          pause("CHECKPOINT_UNAVAILABLE", "Could not preserve progress for the return to dock.");
        } else {
          dispatch_outcome(signal, "DOCK_REQUESTED", "Waiting for the previous action to stop.");
        }
      } else {
        test_ = false;
        auto_return_ = false;
        dispatch_outcome(signal, "RETURN_TO_DOCK");
      }
      return {};
    }
    case Command::SkipSegment:
    case Command::SkipArea: skip(action == Command::SkipArea); return {};
    case Command::RestartArea: {
      if (map_.areas().empty()) throw std::invalid_argument("Record a mowing area before restarting the job.");
      const auto area = argument.empty() ? checkpoint_.area_id : argument;
      if (std::ranges::find(map_.areas(), area) == map_.areas().end()) {
        throw std::invalid_argument("Choose an existing active area to restart.");
      }
      checkpoint_.area_id = area;
      checkpoint_.map_revision = map_.revision();
      reset_plan(checkpoint_);
      restart_required_ = false;
      segments_.clear();
      publish_plan({});
      persist();
      transition_to(state_, "JOB_AREA_RESTARTED", "Issue a separate command to resume mowing.");
      return {};
    }
    case Command::DiscardJob:
      checkpoint_.job_id.clear();
      checkpoint_.area_id.clear();
      checkpoint_.map_revision.clear();
      checkpoint_.skipped = false;
      reset_plan(checkpoint_);
      restart_required_ = false;
      auto_armed_ = resume_after_charge_ = auto_return_ = false;
      segments_.clear();
      publish_plan({});
      persist();
      transition_to(state_, "JOB_DISCARDED", {});
      return {};
    case Command::Record: {
      if (map_.revision().empty()) throw std::invalid_argument("Wait for the map service before recording.");
      if (!argument.empty() && argument != "manual" && argument != "automatic" && argument != "legacy") {
        throw std::invalid_argument("Choose manual, automatic or legacy recording.");
      }
      publish_outputs(true);
      Recording recording;
      recording.map = map_.edit();
      recording.revision = map_.revision();
      recording.collecting = argument == "automatic";
      recording.legacy = argument == "legacy";
      recording_ = std::move(recording);
      dispatch_outcome(outcome(state_, action, conditions()), "RECORDING_STARTED");
      return {};
    }
    case Command::Sample:
      if (argument == "gamepad" && (!recording_ || !recording_->collecting || recording_->automatic)) {
        throw std::invalid_argument("Start polygon collection and select manual points before sampling.");
      }
      record_sample();
      return {};
    case Command::BeginPolygon:
      if (!recording_->samples.empty()) finish_recording_part();
      recording_->type = recording_->area_id.empty() ? "mow" : "obstacle";
      recording_->collecting = true;
      transition_to(state_, "RECORDING_COLLECTION_STARTED", {});
      return {};
    case Command::FinishPolygon:
      recording_->collecting = false;
      if (recording_->samples.size() < 3) {
        recording_->samples.clear();
        recording_pub_->publish(nav_msgs::msg::Path{});
        transition_to(state_, "RECORDING_POLYGON_TOO_SHORT", "Collect at least three points to keep a polygon.");
      } else {
        finish_recording_part();
        transition_to(state_, "RECORDING_COLLECTION_STOPPED", {});
      }
      return {};
    case Command::ToggleRecording: toggle_recording(); return {};
    case Command::EnableAutomaticCollection:
    case Command::DisableAutomaticCollection:
    case Command::ToggleAutomaticCollection:
      if (!recording_ || recording_->type == "dock") {
        throw std::invalid_argument("Automatic point collection is available when recording a polygon.");
      }
      recording_->automatic = action == Command::EnableAutomaticCollection ||
                              (action == Command::ToggleAutomaticCollection && !recording_->automatic);
      transition_to(state_, recording_->automatic ? "RECORDING_AUTOMATIC_ENABLED" : "RECORDING_AUTOMATIC_DISABLED", {});
      return {};
    case Command::StartManualMowing:
      choose_blade_direction(false, true);
      manual_mowing_ = true;
      manual_blade_confirmed_ = false;
      blade_spinup_.emplace(BladeSpinUp{Clock::now()});
      transition_to(state_, "MANUAL_MOWING_AUTHORIZED", {});
      return {};
    case Command::StopManualMowing: stop_manual_mowing("MANUAL_MOWING_STOPPED"); return {};
    case Command::RecordHole:
    case Command::RecordNavigation:
    case Command::RecordDock:
      if (!recording_) throw std::logic_error("Recording is not initialized");
      if (action == Command::RecordDock && (argument == "sample" || argument == "legacy")) {
        sample_dock();
        return {};
      }
      finish_recording_part();
      recording_->type =
          action == Command::RecordHole ? "obstacle" : (action == Command::RecordNavigation ? "nav" : "dock");
      return {};
    case Command::SaveRecording:
      if (argument == "mow_keep" || argument == "navigation_keep") {
        save_recording(argument == "mow_keep" ? "mow" : "nav", true);
      } else {
        save_recording(argument);
      }
      return {};
    case Command::DeleteMaps: {
      if (map_.revision().empty()) throw std::runtime_error("Wait for a saved map revision before clearing the map.");
      auto empty = map_.edit();
      empty["areas"] = Json::array();
      empty["docking_stations"] = Json::array();
      empty.erase("selected_dock_id");
      commit_map(map_.revision(), empty.dump(), true);
      return {};
    }
    case Command::DiscardRecordingDraft:
      stop_manual_mowing("MANUAL_MOWING_STOPPED");
      reset_recording_draft(true);
      transition_to(state_, "RECORDING_DRAFT_DISCARDED", {});
      return {};
    case Command::DiscardRecording:
      recording_.reset();
      recording_pub_->publish(nav_msgs::msg::Path{});
      dispatch_outcome(outcome(state_, action, conditions()), "RECORDING_DISCARDED");
      return {};
    case Command::Unknown: break;
  }
  throw std::invalid_argument("Unknown mission command");
}

void MissionNode::record_sample() {
  if (!recording_ || !conditions().position_ready) throw std::invalid_argument("A fresh map pose is required.");
  auto& samples = recording_->samples;
  if (samples.size() >= 5000) throw std::invalid_argument("The recording sample limit has been reached.");
  if (recording_->type == "dock" && samples.size() >= 2)
    throw std::invalid_argument("Both docking poses were recorded.");
  if (recording_->type == "dock" && !conditions().heading_ready) {
    throw std::invalid_argument("A verified heading is required when recording docking poses.");
  }
  const auto& position = pose_->pose.pose.position;
  if (!samples.empty() &&
      std::hypot(samples.back().position.x - position.x, samples.back().position.y - position.y) < sample_spacing_)
    return;
  samples.push_back(pose_->pose.pose);
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.header.stamp = now();
  for (const auto& sample : samples) {
    geometry_msgs::msg::PoseStamped stamped;
    stamped.header = path.header;
    stamped.pose = sample;
    path.poses.push_back(stamped);
  }
  recording_pub_->publish(path);
}

void MissionNode::finish_recording_part() {
  auto& recording = recording_.value();
  auto& samples = recording.samples;
  if (samples.empty()) return;
  const auto point = [](const geometry_msgs::msg::Pose& pose) {
    return Json{{"x", pose.position.x}, {"y", pose.position.y}};
  };
  if (recording.type == "dock") {
    if (samples.size() != 2) throw std::invalid_argument("Record the approach pose and then the charging pose.");
    const auto dx = samples[1].position.x - samples[0].position.x;
    const auto dy = samples[1].position.y - samples[0].position.y;
    const auto length = std::hypot(dx, dy);
    if (length < 0.1 || length > 8.0 ||
        std::abs(std::remainder(std::atan2(dy, dx) - yaw(samples[1]), 2. * std::numbers::pi)) > 0.35) {
      throw std::invalid_argument("The dock approach must be outside and aligned with the charging pose.");
    }
    const auto id = random_id();
    recording.map["docking_stations"].push_back(Json{{"id", id},
                                                     {"position", point(samples[1])},
                                                     {"heading", yaw(samples[1])},
                                                     {"approach_position", point(samples[0])}});
    if (recording.map["docking_stations"].size() == 1) recording.map["selected_dock_id"] = id;
  } else {
    if (samples.size() < 3) throw std::invalid_argument("Record at least three boundary points.");
    Json outline = Json::array();
    for (const auto& sample : samples) outline.push_back(point(sample));
    const auto id = random_id();
    if (recording.area_id.empty() && (recording.type == "mow" || recording.type == "nav")) recording.area_id = id;
    Json area{{"id", id}, {"outline", outline}, {"properties", {{"type", recording.type}}}};
    recording.map["areas"].push_back(std::move(area));
  }
  samples.clear();
  recording_pub_->publish(nav_msgs::msg::Path{});
}

void MissionNode::toggle_recording() {
  if (!recording_ || recording_->type == "dock") {
    throw std::invalid_argument("Complete the dock recording before collecting a polygon.");
  }
  if (!recording_->collecting && !recording_->samples.empty()) {
    finish_recording_part();
    recording_->type = "obstacle";
  }
  recording_->collecting = !recording_->collecting;
  transition_to(state_, recording_->collecting ? "RECORDING_COLLECTION_STARTED" : "RECORDING_COLLECTION_STOPPED", {});
}

void MissionNode::sample_dock() {
  if (recording_->type != "dock") {
    if (recording_->collecting || !recording_->samples.empty() || !recording_->area_id.empty()) {
      throw std::invalid_argument("Save or discard the current polygon before recording a dock.");
    }
    if (!conditions().position_ready || !conditions().heading_ready) {
      throw std::invalid_argument("A fresh pose and verified heading are required to record the dock.");
    }
    recording_->type = "dock";
  }
  record_sample();
  if (recording_->samples.size() == 2) {
    save_recording({}, true);
  } else {
    transition_to(state_, "DOCK_APPROACH_RECORDED", {});
  }
}

void MissionNode::reset_recording_draft(bool preserve_collection_mode) {
  const auto legacy = recording_->legacy;
  const auto automatic = !preserve_collection_mode || recording_->automatic;
  const auto neutral_seen = recording_->neutral_seen;
  recording_ = Recording{};
  recording_->legacy = legacy;
  recording_->automatic = automatic;
  recording_->neutral_seen = neutral_seen;
  recording_->map = map_.edit();
  recording_->revision = map_.revision();
  recording_pub_->publish(nav_msgs::msg::Path{});
}

void MissionNode::save_recording(const std::string& kind, bool keep_recording) {
  if (!recording_ || !save_client_->service_is_ready())
    throw std::runtime_error("The map save service is unavailable.");
  const auto draft = *recording_;
  try {
    if (!kind.empty()) {
      if (kind != "mow" && kind != "nav") throw std::invalid_argument("Use mow or nav to classify a polygon.");
      if (recording_->type == "dock") throw std::invalid_argument("The dock is saved as a docking station.");
      if (recording_->area_id.empty()) {
        if (recording_->type == "obstacle" || recording_->samples.empty()) {
          throw std::invalid_argument("Record the polygon boundary before saving it.");
        }
        recording_->type = kind;
      } else {
        for (auto& area : recording_->map.at("areas")) {
          if (area.at("id") == recording_->area_id) area.at("properties")["type"] = kind;
        }
      }
    }
    recording_->collecting = false;
    finish_recording_part();
    const auto data = recording_->map.dump();
    Map checked(recording_->revision, data, dock_approach_distance_);
    stop_manual_mowing("MANUAL_MOWING_STOPPED");
    commit_map(recording_->revision, data, false, keep_recording);
  } catch (...) {
    recording_ = draft;
    throw;
  }
}

void MissionNode::commit_map(std::string revision, std::string data, bool clearing, bool keep_recording) {
  if (!save_client_->service_is_ready()) throw std::runtime_error("The map save service is unavailable.");
  auto request = std::make_shared<SaveMap::Request>();
  request->expected_revision = std::move(revision);
  request->map_json = data;
  publish_outputs(true);
  if (recording_) recording_->neutral_seen = false;
  manual_velocity_.reset();
  recording_pending_ = true;
  const bool docking = recording_ && recording_->type == "dock";
  try {
    save_client_->async_send_request(request, [this, data = std::move(data), clearing, keep_recording,
                                               docking](rclcpp::Client<SaveMap>::SharedFuture future) {
      recording_pending_ = false;
      try {
        const auto response = future.get();
        if (!response->success) {
          transition_to(state_, clearing ? "MAP_CLEAR_FAILED" : "RECORDING_SAVE_FAILED", response->reason);
          return;
        }
        map_ = Map(response->revision, data, dock_approach_distance_);
        if (keep_recording && state_ == State::Recording) {
          reset_recording_draft(recording_->legacy);
          transition_to(state_, docking ? "DOCK_RECORDING_SAVED" : "RECORDING_SAVED", {});
          return;
        }
        recording_.reset();
        const auto signal = state_ == State::Recording ? outcome(state_, Command::DiscardRecording, conditions()) : "";
        dispatch_outcome(signal, clearing ? "MAP_CLEARED" : "RECORDING_SAVED");
      } catch (const std::exception& error) {
        transition_to(state_, clearing ? "MAP_CLEAR_FAILED" : "RECORDING_SAVE_FAILED", error.what());
      }
    });
  } catch (...) {
    recording_pending_ = false;
    throw;
  }
}

}  // namespace openmower_mission

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<openmower_mission::MissionNode>();
    node->attach_viewer();
    rclcpp::spin(node);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("openmower_mission"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
