#include <stdexcept>

#include "openmower_mission/graph.hpp"

using namespace openmower_mission;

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
  const auto check = [&](State from, State to) {
    if (from != to && !edges.at(std::string(name(from))).contains(std::string(name(to)))) {
      throw std::runtime_error("Transition missing from " + std::string(name(from)) + " to " + std::string(name(to)));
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
      for (const auto command : commands) check(state, transition(state, command, c));
      for (const auto event : events) check(state, transition(state, event, c));
    }
  }

  for (const auto state : {State::Docked, State::Undocking, State::Acquire, State::Planning, State::Transit,
                           State::SpinUp, State::Cutting, State::Paused, State::Planning, State::Emergency,
                           State::Paused, State::DockTransit, State::DockApproach, State::DockSettle, State::Docked}) {
    graph.move(state);
  }
  bool rejected = false;
  try {
    graph.move(State::Cutting);
  } catch (const std::logic_error&) {
    rejected = true;
  }
  if (!rejected) throw std::runtime_error("The chart accepted an unregistered edge");
}
