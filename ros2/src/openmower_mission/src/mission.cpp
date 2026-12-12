#include "openmower_mission/mission.hpp"

namespace openmower_mission {

std::string_view name(State state) {
  constexpr std::array names{"Ready",          "Docked",      "Recording",      "Undocking",       "Acquire",
                             "Planning",       "Transit",     "SpinUp",         "Cutting",         "Transfer",
                             "NavigationTest", "DockTransit", "DockApproach",   "DockSettle",      "DockReacquire",
                             "Paused",         "Emergency",   "RecoveryBackup", "RecoveryForward", "Extension"};
  return names.at(static_cast<std::size_t>(state));
}

std::string_view name(Command command) {
  constexpr std::array names{"StartMowing",
                             "Resume",
                             "Pause",
                             "Dock",
                             "StartNavigationTest",
                             "SkipSegment",
                             "SkipArea",
                             "RestartArea",
                             "DiscardJob",
                             "StartRecording",
                             "SampleRecording",
                             "RecordHole",
                             "RecordNavigationArea",
                             "RecordDock",
                             "SaveRecording",
                             "DiscardRecording",
                             "StartManualMowing",
                             "StopManualMowing",
                             "DeleteMaps",
                             "AcknowledgeEmergency",
                             "ToggleRecording",
                             "ToggleAutomaticCollection",
                             "BeginPolygon",
                             "FinishPolygon",
                             "EnableAutomaticCollection",
                             "DisableAutomaticCollection",
                             "DiscardRecordingDraft",
                             ""};
  return names.at(static_cast<std::size_t>(command));
}

Command parse_command(std::string_view value) {
  for (const auto command : commands) {
    if (name(command) == value) return command;
  }
  return Command::Unknown;
}

bool is_job_state(State state) {
  return state == State::Undocking || state == State::Acquire || state == State::Planning || state == State::Transit ||
         state == State::SpinUp || state == State::Cutting || state == State::Transfer ||
         state == State::NavigationTest || is_recovery_state(state);
}

bool is_navigation_state(State state) {
  return state == State::Undocking || state == State::Transit || state == State::Cutting || state == State::Transfer ||
         state == State::NavigationTest || state == State::DockTransit || state == State::DockApproach ||
         is_recovery_state(state);
}

bool is_recovery_state(State state) {
  return state == State::RecoveryBackup || state == State::RecoveryForward;
}

bool is_dock_state(State state) {
  return state == State::DockTransit || state == State::DockApproach || state == State::DockSettle ||
         state == State::DockReacquire;
}

bool needs_global_fix(State state) {
  return state == State::Transit || state == State::SpinUp || state == State::Cutting || state == State::Transfer ||
         state == State::NavigationTest || state == State::DockTransit || is_recovery_state(state);
}

std::string_view rejection(State state, Command command, const Conditions& c) {
  if (command == Command::Unknown) return "UNKNOWN_COMMAND";
  if (command == Command::Acknowledge) {
    if (state != State::Emergency) return "NO_EMERGENCY_TO_ACKNOWLEDGE";
    if (!c.hardware_fresh) return "HARDWARE_STATUS_STALE";
    if (!c.emergency_clear) return "EMERGENCY_CAUSE_NOT_CLEAR";
    if (c.writing) return "REQUEST_PENDING";
    return c.storage_ok ? "" : "CHECKPOINT_UNAVAILABLE";
  }
  if (state == State::Emergency) return "EMERGENCY_ACKNOWLEDGEMENT_REQUIRED";
  if (state == State::Extension) return command == Command::Pause ? "" : "PASSIVE_STATE_ACTIVE";
  if (command == Command::Pause) {
    return is_job_state(state) || is_dock_state(state) || c.return_pending || c.manual_mowing ? "" : "NOT_RUNNING";
  }
  if (c.writing) return "REQUEST_PENDING";
  if (c.return_pending && command != Command::Dock) return "RETURN_TO_DOCK_PENDING";
  if (command == Command::Dock && is_job_state(state)) {
    if (!c.hardware_fresh) return "HARDWARE_STATUS_STALE";
    if (!c.emergency_clear) return "EMERGENCY_CAUSE_NOT_CLEAR";
    if (!c.storage_ok) return "CHECKPOINT_UNAVAILABLE";
    return c.has_dock ? "" : "NO_DOCK";
  }

  switch (command) {
    case Command::DeleteMaps:
      if (state != State::Ready && state != State::Docked && state != State::Recording) return "MAP_EDIT_NOT_ALLOWED";
      if (c.manual_mowing || !c.goal_idle) return "STOP_BEFORE_EDITING_MAP";
      return c.storage_ok ? "" : "CHECKPOINT_UNAVAILABLE";
    case Command::DiscardRecording:
    case Command::DiscardRecordingDraft: return state == State::Recording ? "" : "NOT_RECORDING";
    case Command::StopManualMowing: return state == State::Recording && c.manual_mowing ? "" : "MANUAL_MOWING_INACTIVE";
    case Command::StartManualMowing:
      if (state != State::Recording) return "NOT_RECORDING";
      if (c.manual_mowing) return "MANUAL_MOWING_ACTIVE";
      if (!c.goal_idle) return "PREVIOUS_GOAL_NOT_IDLE";
      if (!c.storage_ok) return "CHECKPOINT_UNAVAILABLE";
      if (!c.hardware_fresh) return "HARDWARE_STATUS_STALE";
      if (!c.emergency_clear) return "EMERGENCY_CAUSE_NOT_CLEAR";
      if (!c.drive_ready) return "DRIVE_NOT_READY";
      if (c.dock_contact) return "MANUAL_MOWING_DOCKED";
      if (!c.position_ready || !c.heading_ready) return "LOCALIZATION_NOT_READY";
      if (!c.mower_enabled) return "MOWER_DISABLED";
      if (!c.blade_feedback) return "BLADE_CONFIRMATION_UNAVAILABLE";
      if (c.rain_hold) return "RAIN_HOLD";
      if (c.power_hold) return "CHARGE_OR_COOLING_HOLD";
      return c.manual_input ? "" : "MANUAL_INPUT_REQUIRED";
    case Command::BeginPolygon:
    case Command::FinishPolygon:
    case Command::EnableAutomaticCollection:
    case Command::DisableAutomaticCollection:
    case Command::Sample:
    case Command::RecordHole:
    case Command::RecordNavigation:
    case Command::RecordDock:
    case Command::SaveRecording:
    case Command::ToggleRecording:
    case Command::ToggleAutomaticCollection:
      if (state != State::Recording) return "NOT_RECORDING";
      if (command == Command::Sample) {
        if (!c.position_ready) return "POSITION_NOT_READY";
        if (c.recording_polygon && (!c.recording_collecting || c.recording_automatic))
          return "MANUAL_COLLECTION_INACTIVE";
      }
      if (command == Command::BeginPolygon && (!c.recording_polygon || c.recording_collecting))
        return "POLYGON_ALREADY_ACTIVE_OR_DOCK_RECORDING";
      if (command == Command::FinishPolygon && (!c.recording_polygon || !c.recording_collecting))
        return "POLYGON_COLLECTION_INACTIVE";
      if (command == Command::EnableAutomaticCollection &&
          (!c.recording_polygon || !c.recording_collecting || c.recording_automatic))
        return "AUTOMATIC_COLLECTION_UNAVAILABLE";
      if (command == Command::DisableAutomaticCollection &&
          (!c.recording_polygon || !c.recording_collecting || !c.recording_automatic))
        return "AUTOMATIC_COLLECTION_INACTIVE";
      if (command == Command::SaveRecording && c.recording_polygon && !c.recording_polygon_ready)
        return "NO_RECORDED_BOUNDARY";
      return "";
    case Command::SkipSegment:
    case Command::SkipArea:
      if (!c.has_job || c.test || !(is_job_state(state) || state == State::Paused)) {
        return "NO_ACTIVE_MOWING_JOB";
      }
      if (!c.job_area_current) return "JOB_AREA_UNAVAILABLE";
      if (command == Command::SkipSegment && !c.has_segment) return "NO_ACTIVE_SEGMENT";
      if (state == State::Paused && !c.goal_idle) return "PREVIOUS_GOAL_NOT_IDLE";
      return c.storage_ok ? "" : "CHECKPOINT_UNAVAILABLE";
    case Command::RestartArea:
    case Command::DiscardJob:
      if (state != State::Paused && state != State::Ready && state != State::Docked) {
        return "STOP_MISSION_FIRST";
      }
      if (!c.has_job) return "NO_ACTIVE_MOWING_JOB";
      if (!c.goal_idle) return "PREVIOUS_GOAL_NOT_IDLE";
      return c.storage_ok ? "" : "CHECKPOINT_UNAVAILABLE";
    default: break;
  }

  if (state != State::Paused && state != State::Ready && state != State::Docked) {
    return "STOP_MISSION_FIRST";
  }
  if (!c.goal_idle) return "PREVIOUS_GOAL_NOT_IDLE";
  if (command == Command::Record) return c.map_available ? "" : "MAP_UNAVAILABLE";
  if (!c.storage_ok) return "CHECKPOINT_UNAVAILABLE";
  if (!c.hardware_fresh) return "HARDWARE_STATUS_STALE";
  if (!c.emergency_clear) return "EMERGENCY_CAUSE_NOT_CLEAR";
  if (!c.drive_ready) return "DRIVE_NOT_READY";
  if (!c.heading_ready || (!c.position_ready && !c.dock_contact)) return "LOCALIZATION_NOT_READY";
  if (!c.navigation_ready && !(command == Command::Dock && c.dock_contact)) return "NAVIGATION_NOT_READY";
  if (command == Command::Dock) return c.has_dock ? "" : "NO_DOCK";
  if (!c.has_area) return "NO_MOWING_AREA";
  if (!c.has_dock) return "NO_DOCK";
  if (c.rain_hold) return "RAIN_HOLD";
  if (c.power_hold) return "CHARGE_OR_COOLING_HOLD";
  if (command == Command::Test) return "";
  if (c.manual_pause) return "MANUAL_MOWING_HOLD";
  if (!c.mower_enabled) return "MOWER_DISABLED";
  if (!c.blade_feedback) return "BLADE_CONFIRMATION_UNAVAILABLE";
  if (command == Command::Resume && !c.has_job) return "NO_ACTIVE_MOWING_JOB";
  if (c.has_job && !c.resumable) return "RESTART_AREA_REQUIRED";
  return "";
}

std::string_view outcome(State state, Command command, const Conditions& c) {
  if (!rejection(state, command, c).empty()) return {};
  switch (command) {
    case Command::Start:
    case Command::Resume:
    case Command::Test: return c.dock_contact ? "start_from_dock" : "start_from_field";
    case Command::Pause: return state == State::Recording || state == State::Paused ? "" : "pause_requested";
    case Command::SkipSegment:
    case Command::SkipArea: return state == State::Paused ? "" : "skip_requested";
    case Command::Dock:
      if (is_job_state(state)) return "return_requested";
      return c.dock_contact ? "already_in_contact" : "return_authorized";
    case Command::Record: return "recording_authorized";
    case Command::DiscardRecording:
      if (c.dock_contact) return "recording_finished_docked";
      return c.has_job ? "recording_finished_with_job" : "recording_finished";
    default: return {};
  }
}

std::string_view outcome(State state, Event event, const Conditions& c) {
  if (event == Event::Trip) return state == State::Emergency ? "" : "hardware_trip";
  if (state == State::Emergency) {
    if (event == Event::EmergencyCleared)
      return c.has_job ? "emergency_acknowledged_with_job" : "emergency_acknowledged";
    return {};
  }
  if (event == Event::Fault || event == Event::Stop) return state == State::Paused ? "" : "fault";
  switch (event) {
    case Event::DockDetected: return state == State::Ready ? "dock_detected" : "";
    case Event::DockLost: return state == State::Docked ? "dock_lost" : "";
    case Event::Redock: return state == State::Docked ? "redock_authorized" : "";
    case Event::Undocked: return state == State::Undocking ? "dock_exited" : "";
    case Event::PoseAcquired:
      if (state == State::Acquire) return c.redocking ? "redock_pose_ready" : "field_pose_ready";
      return state == State::DockReacquire ? "dock_pose_reacquired" : "";
    case Event::PlanReady: return state == State::Planning ? "plan_validated" : "";
    case Event::AtSegment:
      if (state == State::Transit) {
        if (c.test) return "test_segment_ready";
        return c.cut_segment ? "cut_segment_ready" : "transfer_segment_ready";
      }
      break;
    case Event::BladeReady: return state == State::SpinUp ? "blade_confirmed" : "";
    case Event::NextSegment:
    case Event::NextArea:
    case Event::Finished:
      if (state == State::Cutting || state == State::Transfer || state == State::NavigationTest) {
        if (event == Event::NextArea) return "area_verified";
        if (event == Event::NextSegment) {
          if (state == State::Cutting) return "cut_verified";
          return state == State::Transfer ? "transfer_verified" : "test_segment_verified";
        }
        return c.has_dock && !c.test ? "job_finished_return" : "job_finished_idle";
      }
      break;
    case Event::RecoverApproach: return state == State::Transit ? "recover_approach" : "";
    case Event::RecoveryTryForward: return state == State::RecoveryBackup ? "recovery_try_forward" : "";
    case Event::RetryApproach: return is_recovery_state(state) ? "approach_retry" : "";
    case Event::FixRecovered:
      return state == State::SpinUp || state == State::Cutting || state == State::Transfer ||
                     state == State::NavigationTest
                 ? "fix_recovered"
                 : "";
    case Event::DockAligned: return state == State::DockTransit ? "dock_aligned" : "";
    case Event::Contact: return state == State::DockApproach ? "dock_contact" : "";
    case Event::Settled: return state == State::DockSettle ? "charge_confirmed" : "";
    case Event::RetryDock: return is_dock_state(state) && state != State::DockReacquire ? "dock_retry" : "";
    default: break;
  }
  return {};
}

std::optional<State> builtin_state(std::string_view id) {
  for (const auto state : states) {
    if (name(state) == id) return state;
  }
  return std::nullopt;
}

namespace {

struct DestinationRule {
  std::string_view outcome;
  State active;
  bool allow_passive_hold{false};
};

// These are authority constraints for XML edges. The chart chooses the actual
// destination. A hook may only compose an operation authorized by its entry outcome.
constexpr std::array rules{
    DestinationRule{"idle_entered", State::Ready, true},
    DestinationRule{"start_from_dock", State::Undocking},
    DestinationRule{"start_from_field", State::Planning},
    DestinationRule{"pause_requested", State::Paused},
    DestinationRule{"return_requested", State::Paused},
    DestinationRule{"already_in_contact", State::DockSettle},
    DestinationRule{"return_authorized", State::DockTransit},
    DestinationRule{"recording_authorized", State::Recording},
    DestinationRule{"recording_finished_docked", State::Docked},
    DestinationRule{"recording_finished_with_job", State::Paused, true},
    DestinationRule{"recording_finished", State::Ready, true},
    DestinationRule{"skip_requested", State::Paused},
    DestinationRule{"fault", State::Paused},
    DestinationRule{"hardware_trip", State::Emergency},
    DestinationRule{"dock_detected", State::Docked},
    DestinationRule{"dock_lost", State::Ready, true},
    DestinationRule{"redock_authorized", State::Undocking},
    DestinationRule{"dock_exited", State::Acquire},
    DestinationRule{"field_pose_ready", State::Planning},
    DestinationRule{"redock_pose_ready", State::DockTransit},
    DestinationRule{"dock_pose_reacquired", State::DockTransit},
    DestinationRule{"plan_validated", State::Transit, true},
    DestinationRule{"recover_approach", State::RecoveryBackup},
    DestinationRule{"recovery_try_forward", State::RecoveryForward},
    DestinationRule{"approach_retry", State::Transit, true},
    DestinationRule{"fix_recovered", State::Transit, true},
    DestinationRule{"test_segment_ready", State::NavigationTest, true},
    DestinationRule{"cut_segment_ready", State::SpinUp, true},
    DestinationRule{"transfer_segment_ready", State::Transfer, true},
    DestinationRule{"blade_confirmed", State::Cutting},
    DestinationRule{"cut_verified", State::Transit, true},
    DestinationRule{"transfer_verified", State::Transit, true},
    DestinationRule{"test_segment_verified", State::Transit, true},
    DestinationRule{"area_verified", State::Planning, true},
    DestinationRule{"job_finished_return", State::DockTransit, true},
    DestinationRule{"job_finished_idle", State::Ready, true},
    DestinationRule{"dock_aligned", State::DockApproach},
    DestinationRule{"dock_contact", State::DockSettle},
    DestinationRule{"charge_confirmed", State::Docked, true},
    DestinationRule{"dock_retry", State::DockReacquire},
    DestinationRule{"emergency_acknowledged", State::Ready},
    DestinationRule{"emergency_acknowledged_with_job", State::Paused},
};

}  // namespace

bool allowed_destination(std::string_view signal, State target) {
  for (const auto& rule : rules) {
    if (rule.outcome == signal) {
      return target == rule.active ||
             (rule.allow_passive_hold && (target == State::Paused || target == State::Extension));
    }
  }
  return false;
}

std::set<std::string> mission_outcomes() {
  std::set<std::string> result{"Shutdown"};
  for (const auto& rule : rules) result.emplace(rule.outcome);
  return result;
}

}  // namespace openmower_mission
