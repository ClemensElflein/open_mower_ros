#include <stdexcept>

#include "openmower_mission/graph.hpp"

using namespace openmower_mission;

/// Check command and event coverage against the XML chart and execute a representative mission route.
int main(int argc, char** argv) {
  if (argc != 2) throw std::invalid_argument("Provide the mission XML");
  Conditions c;
  c.hardware_fresh = c.emergency_clear = c.drive_ready = c.position_ready = c.heading_ready = c.navigation_ready = true;
  c.has_dock = c.has_area = c.blade_feedback = c.mower_enabled = c.resumable = c.has_segment = true;
  const std::array events{Event::Stop,         Event::Trip,        Event::Fault,
                          Event::DockDetected, Event::DockLost,    Event::Undocked,
                          Event::PoseAcquired, Event::PlanReady,   Event::AtSegment,
                          Event::BladeReady,   Event::NextSegment, Event::NextArea,
                          Event::Finished,     Event::DockAligned, Event::Contact,
                          Event::Settled,      Event::RetryDock,   Event::EmergencyCleared,
                          Event::Redock};

  Graph graph(argv[1], State::Ready);
  const auto& edges = graph.machine()->get_transitions();
  const auto check = [&](State from, std::string_view signal) {
    if (!signal.empty() && !edges.at(std::string(name(from))).contains(std::string(signal))) {
      throw std::runtime_error("Transition missing from " + std::string(name(from)) + " / " + std::string(signal));
    }
  };
  for (const auto state : states) {
    for (unsigned flags = 0; flags < 64; ++flags) {
      c.dock_contact = flags & 1;
      c.has_job = flags & 2;
      c.test = flags & 4;
      c.cut_segment = flags & 8;
      c.has_dock = flags & 16;
      c.redocking = flags & 32;
      for (const auto command : commands) check(state, outcome(state, command, c));
      for (const auto event : events) check(state, outcome(state, event, c));
    }
  }

  const std::array route{
      std::pair{"dock_detected", "Docked"},          std::pair{"start_from_dock", "Undocking"},
      std::pair{"dock_exited", "Acquire"},           std::pair{"field_pose_ready", "Planning"},
      std::pair{"plan_validated", "Transit"},        std::pair{"cut_segment_ready", "SpinUp"},
      std::pair{"blade_confirmed", "Cutting"},       std::pair{"cut_verified", "Transit"},
      std::pair{"pause_requested", "Paused"},        std::pair{"start_from_field", "Planning"},
      std::pair{"hardware_trip", "Emergency"},       std::pair{"emergency_acknowledged_with_job", "Paused"},
      std::pair{"return_authorized", "DockTransit"}, std::pair{"dock_aligned", "DockApproach"},
      std::pair{"dock_contact", "DockSettle"},       std::pair{"charge_confirmed", "Docked"},
  };
  for (const auto& [signal, expected] : route) {
    if (graph.dispatch(signal) != expected)
      throw std::runtime_error("Incorrect XML destination for " + std::string(signal));
  }
  bool rejected = false;
  try {
    graph.dispatch("blade_confirmed");
  } catch (const std::logic_error&) {
    rejected = true;
  }
  if (!rejected) throw std::runtime_error("The chart accepted an unregistered edge");
}
