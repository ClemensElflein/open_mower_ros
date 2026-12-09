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
  bool legacy_recording{false};
  bool recording_collecting{false};
  bool recording_automatic{false};
  bool recording_polygon_ready{false};
  bool recording_polygon{false};
};

std::string_view name(State state);
std::string_view name(Command command);
Command parse_command(std::string_view value);
bool is_job_state(State state);
bool is_navigation_state(State state);
bool is_recovery_state(State state);
bool is_dock_state(State state);
bool needs_global_fix(State state);
std::string_view rejection(State state, Command command, const Conditions& conditions);
std::string_view outcome(State state, Command command, const Conditions& conditions);
std::string_view outcome(State state, Event event, const Conditions& conditions);
std::optional<State> builtin_state(std::string_view id);
bool allowed_destination(std::string_view outcome, State target);
std::set<std::string> mission_outcomes();

}  // namespace openmower_mission
