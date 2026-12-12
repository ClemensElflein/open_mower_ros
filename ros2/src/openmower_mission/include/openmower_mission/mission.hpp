#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <string_view>

namespace openmower_mission {

enum class State {
  Ready,
  Docked,
  Recording,
  Undocking,
  Acquire,
  Planning,
  Transit,
  SpinUp,
  Cutting,
  Transfer,
  NavigationTest,
  DockTransit,
  DockApproach,
  DockSettle,
  DockReacquire,
  Paused,
  Emergency,
  RecoveryBackup,
  RecoveryForward,
  Extension
};

/// Built-in states considered during chart lookup and transition validation.
constexpr std::array states{State::Ready,        State::Docked,         State::Recording,      State::Undocking,
                            State::Acquire,      State::Planning,       State::Transit,        State::SpinUp,
                            State::Cutting,      State::Transfer,       State::NavigationTest, State::DockTransit,
                            State::DockApproach, State::DockSettle,     State::DockReacquire,  State::Paused,
                            State::Emergency,    State::RecoveryBackup, State::RecoveryForward};

enum class Command {
  Start,
  Resume,
  Pause,
  Dock,
  Test,
  SkipSegment,
  SkipArea,
  RestartArea,
  DiscardJob,
  Record,
  Sample,
  RecordHole,
  RecordNavigation,
  RecordDock,
  SaveRecording,
  DiscardRecording,
  StartManualMowing,
  StopManualMowing,
  DeleteMaps,
  Acknowledge,
  ToggleRecording,
  ToggleAutomaticCollection,
  BeginPolygon,
  FinishPolygon,
  EnableAutomaticCollection,
  DisableAutomaticCollection,
  DiscardRecordingDraft,
  Unknown
};

/// Recognized mission commands used for parsing and availability checks.
constexpr std::array commands{Command::Start,
                              Command::Resume,
                              Command::Pause,
                              Command::Dock,
                              Command::Test,
                              Command::SkipSegment,
                              Command::SkipArea,
                              Command::RestartArea,
                              Command::DiscardJob,
                              Command::Record,
                              Command::Sample,
                              Command::RecordHole,
                              Command::RecordNavigation,
                              Command::RecordDock,
                              Command::SaveRecording,
                              Command::DiscardRecording,
                              Command::StartManualMowing,
                              Command::StopManualMowing,
                              Command::DeleteMaps,
                              Command::Acknowledge,
                              Command::ToggleRecording,
                              Command::ToggleAutomaticCollection,
                              Command::BeginPolygon,
                              Command::FinishPolygon,
                              Command::EnableAutomaticCollection,
                              Command::DisableAutomaticCollection,
                              Command::DiscardRecordingDraft};

enum class Event {
  Stop,
  Trip,
  Fault,
  DockDetected,
  DockLost,
  Redock,
  Undocked,
  PoseAcquired,
  PlanReady,
  AtSegment,
  BladeReady,
  NextSegment,
  NextArea,
  Finished,
  DockAligned,
  Contact,
  Settled,
  RetryDock,
  EmergencyCleared,
  RecoverApproach,
  RecoveryTryForward,
  RetryApproach,
  FixRecovered
};

struct Conditions {
  bool hardware_fresh{false};
  bool emergency_clear{false};
  bool drive_ready{false};
  bool navigation_ready{false};
  bool position_ready{false};
  bool heading_ready{false};
  bool odometry_ready{false};
  bool dock_contact{false};
  bool map_available{false};
  bool has_dock{false};
  bool has_area{false};
  bool blade_feedback{false};
  bool mower_enabled{false};
  bool has_job{false};
  bool job_area_current{false};
  bool resumable{false};
  bool has_segment{false};
  bool goal_idle{true};
  bool return_pending{false};
  bool writing{false};
  bool storage_ok{true};
  bool rain_hold{false};
  bool power_hold{false};
  bool test{false};
  bool cut_segment{false};
  bool redocking{false};
  bool manual_mowing{false};
  bool manual_input{false};
  bool manual_pause{false};
  bool recording_collecting{false};
  bool recording_automatic{false};
  bool recording_polygon_ready{false};
  bool recording_polygon{false};
};

/// Return the chart and snapshot identifier for a mission state.
std::string_view name(State state);
/// Return the public service spelling for a command.
std::string_view name(Command command);
/// Resolve an exact command name or return Command::Unknown.
Command parse_command(std::string_view value);
/// Identify job and navigation-test phases, including approach recovery.
bool is_job_state(State state);
/// Check whether this phase can own a navigation or recovery motion.
bool is_navigation_state(State state);
/// Identify the backup and forward legs of approach recovery.
bool is_recovery_state(State state);
/// Identify phases of return, final approach, settling and dock reacquisition.
bool is_dock_state(State state);
/// Determine whether this phase requires qualified global position and heading.
bool needs_global_fix(State state);
/// Return the first unmet command prerequisite as a reason code, or an empty view if permitted.
std::string_view rejection(State state, Command command, const Conditions& conditions);
/// Resolve an admitted command to a chart signal, leaving local or rejected commands unmapped.
std::string_view outcome(State state, Command command, const Conditions& conditions);
/// Translate an internal event into a chart signal for the current state and conditions.
std::string_view outcome(State state, Event event, const Conditions& conditions);
/// Resolve a built-in chart identifier without interpreting plugin names.
std::optional<State> builtin_state(std::string_view id);
/// Check that an XML edge enters an authorized behavior or an explicitly allowed passive hold.
bool allowed_destination(std::string_view outcome, State target);
/// Collect all recognized chart outcomes, including shutdown, for YASMIN registration.
std::set<std::string> mission_outcomes();

}  // namespace openmower_mission
