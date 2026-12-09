#include "openmower_mission/mission.hpp"

namespace openmower_mission {

std::string_view name(State state) {
  constexpr std::array names{"Ready",          "Docked",      "Recording",    "Undocking",  "Acquire",
                             "Planning",       "Transit",     "SpinUp",       "Cutting",    "Transfer",
                             "NavigationTest", "DockTransit", "DockApproach", "DockSettle", "DockReacquire",
                             "Paused",         "Emergency"};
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
         state == State::NavigationTest;
}

bool is_navigation_state(State state) {
  return state == State::Undocking || state == State::Transit || state == State::Cutting || state == State::Transfer ||
         state == State::NavigationTest || state == State::DockTransit || state == State::DockApproach;
}

bool is_dock_state(State state) {
  return state == State::DockTransit || state == State::DockApproach || state == State::DockSettle ||
         state == State::DockReacquire;
}

bool needs_global_fix(State state) {
  return state == State::Transit || state == State::SpinUp || state == State::Cutting || state == State::Transfer ||
         state == State::NavigationTest || state == State::DockTransit;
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
    case Command::DiscardRecording: return state == State::Recording ? "" : "NOT_RECORDING";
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
    case Command::Sample:
    case Command::RecordHole:
    case Command::RecordNavigation:
    case Command::RecordDock:
    case Command::SaveRecording:
    case Command::ToggleRecording:
    case Command::ToggleAutomaticCollection:
      if (state != State::Recording) return "NOT_RECORDING";
      if (command == Command::Sample && !c.position_ready) return "POSITION_NOT_READY";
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
  if (command == Command::Record) return "";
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
  if (!c.mower_enabled) return "MOWER_DISABLED";
  if (!c.blade_feedback) return "BLADE_CONFIRMATION_UNAVAILABLE";
  if (command == Command::Resume && !c.has_job) return "NO_ACTIVE_MOWING_JOB";
  if (c.has_job && !c.resumable) return "RESTART_AREA_REQUIRED";
  return "";
}

State transition(State state, Command command, const Conditions& c) {
  if (!rejection(state, command, c).empty()) return state;
  switch (command) {
    case Command::Start:
    case Command::Resume:
    case Command::Test: return c.dock_contact ? State::Undocking : State::Planning;
    case Command::Pause: return state == State::Recording ? state : State::Paused;
    case Command::SkipSegment:
    case Command::SkipArea: return State::Paused;
    case Command::Dock:
      if (is_job_state(state)) return State::Paused;
      return c.dock_contact ? State::DockSettle : State::DockTransit;
    case Command::Record: return State::Recording;
    case Command::DiscardRecording: return c.dock_contact ? State::Docked : (c.has_job ? State::Paused : State::Ready);
    default: return state;
  }
}

State transition(State state, Event event, const Conditions& c) {
  if (event == Event::Trip) return State::Emergency;
  if (state == State::Emergency) {
    if (event == Event::EmergencyCleared) return c.has_job ? State::Paused : State::Ready;
    return state;
  }
  if (event == Event::Fault || event == Event::Stop) return State::Paused;
  switch (event) {
    case Event::DockDetected: return state == State::Ready ? State::Docked : state;
    case Event::DockLost: return state == State::Docked ? State::Ready : state;
    case Event::Redock: return state == State::Docked ? State::Undocking : state;
    case Event::Undocked: return state == State::Undocking ? State::Acquire : state;
    case Event::PoseAcquired:
      if (state == State::Acquire) return c.redocking ? State::DockTransit : State::Planning;
      return state == State::DockReacquire ? State::DockTransit : state;
    case Event::PlanReady: return state == State::Planning ? State::Transit : state;
    case Event::AtSegment:
      if (state == State::Transit) {
        if (c.test) return State::NavigationTest;
        return c.cut_segment ? State::SpinUp : State::Transfer;
      }
      break;
    case Event::BladeReady: return state == State::SpinUp ? State::Cutting : state;
    case Event::NextSegment:
    case Event::NextArea:
    case Event::Finished:
      if (state == State::Cutting || state == State::Transfer || state == State::NavigationTest) {
        if (event == Event::NextSegment) return State::Transit;
        if (event == Event::NextArea) return State::Planning;
        return c.has_dock && !c.test ? State::DockTransit : State::Ready;
      }
      break;
    case Event::DockAligned: return state == State::DockTransit ? State::DockApproach : state;
    case Event::Contact: return state == State::DockApproach ? State::DockSettle : state;
    case Event::Settled: return state == State::DockSettle ? State::Docked : state;
    case Event::RetryDock: return is_dock_state(state) ? State::DockReacquire : state;
    default: break;
  }
  return state;
}

}  // namespace openmower_mission
