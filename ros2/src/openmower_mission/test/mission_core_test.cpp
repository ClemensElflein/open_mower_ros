#include <unistd.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <stdexcept>

#include "openmower_mission/checkpoint.hpp"
#include "openmower_mission/mission.hpp"
#include "openmower_mission/progress.hpp"
#include "openmower_mission/undock.hpp"

using namespace openmower_mission;
using namespace std::chrono_literals;

namespace {
/// Throw with the failing mission invariant.
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}  // namespace

/// Exercise mission decisions, checkpoint recovery and independently verified path progress.
int main() {
  Conditions c;
  require(rejection(State::Ready, Command::DeleteMaps, c).empty() &&
              !rejection(State::Cutting, Command::DeleteMaps, c).empty(),
          "Map clear must be a stopped operator action");
  require(!rejection(State::Ready, Command::Start, c).empty(), "Boot allowed movement");
  require(rejection(State::Ready, Command::Record, c) == "MAP_UNAVAILABLE",
          "Recording was advertised before the first map response");
  c.map_available = true;
  require(rejection(State::Ready, Command::Record, c).empty(), "An empty map cannot be edited");
  c.hardware_fresh = c.emergency_clear = c.drive_ready = c.position_ready = c.heading_ready = c.navigation_ready = true;
  c.has_dock = c.has_area = c.dock_contact = true;
  require(rejection(State::Docked, Command::Start, c) == "MOWER_DISABLED", "Mowing allowed while disabled");
  require(rejection(State::Docked, Command::Test, c).empty(), "Disabling mowing also disabled the blade-off test");
  c.mower_enabled = true;
  require(rejection(State::Docked, Command::Start, c) == "BLADE_CONFIRMATION_UNAVAILABLE",
          "Mowing allowed without measured feedback");
  require(outcome(State::Docked, Command::Test, c) == "start_from_dock",
          "The blade-off test should be possible without blade feedback");
  c.blade_feedback = true;
  c.has_job = true;
  c.goal_idle = false;
  require(outcome(State::Cutting, Command::Dock, c) == "return_requested",
          "Return to dock did not stop the active cut first");
  require(rejection(State::Paused, Command::Resume, c) == "PREVIOUS_GOAL_NOT_IDLE",
          "Resume allowed during unconfirmed cancellation");
  require(outcome(State::Emergency, Command::Acknowledge, c).empty(),
          "Acknowledgement request cleared a trip before evidence");
  require(outcome(State::Emergency, Event::EmergencyCleared, c) == "emergency_acknowledged_with_job",
          "Acknowledgement restarted the job");
  require(outcome(State::Cutting, Event::Trip, c) == "hardware_trip", "Emergency failed to preempt cutting");
  require(outcome(State::DockApproach, Event::Contact, c) == "dock_contact", "Dock contact bypassed settling");
  require(outcome(State::DockSettle, Event::Settled, c) == "charge_confirmed",
          "Sustained charge did not finish docking");

  c.goal_idle = true;
  c.dock_contact = false;
  require(rejection(State::Recording, Command::StartManualMowing, c) == "MANUAL_INPUT_REQUIRED",
          "Manual blade start was allowed with no live input");
  c.manual_input = true;
  require(rejection(State::Recording, Command::StartManualMowing, c).empty(),
          "Manual blade start refused fresh guards");
  c.manual_mowing = true;
  require(rejection(State::Recording, Command::StopManualMowing, c).empty(),
          "Manual blade could not be stopped explicitly");
  require(outcome(State::Recording, Command::Pause, c).empty(), "Manual mowing pause discarded recording");
  require(outcome(State::Docked, Event::Redock, c) == "redock_authorized",
          "Authorized redock did not enter the guarded exit");
  c.redocking = true;
  require(outcome(State::Acquire, Event::PoseAcquired, c) == "redock_pose_ready",
          "Redock attempted to restart the mowing job");

  constexpr double right_angle = std::numbers::pi / 2.;
  const auto straight = undock_trajectory({{4., 7.}, right_angle}, 2., 0., 0., false);
  require(distance(straight.back().position, {4., 5.}) < 1e-8, "Configured straight distance was not applied");
  const auto angled = undock_trajectory({{0., 0.}, 0.}, 1., 1., -right_angle, false);
  require(distance(angled.back().position, {-1., 1.}) < 1e-8 && angled.back().heading == -right_angle,
          "The fixed-angle second leg has the wrong endpoint");
  const auto curved = undock_trajectory({{0., 0.}, 0.}, 1., 1., right_angle, true);
  require(distance(curved.back().position, {-1. - 1. / right_angle, -1. / right_angle}) < 1e-8 &&
              curved.back().heading == right_angle,
          "The curved reverse exit has the wrong endpoint or heading");
  const auto varying = undock_trajectory({{0., 0.}, 0.}, 1., 1., -right_angle / 3., true);
  require(varying.back().position.y > 0. && varying.back().heading < 0.,
          "The sampled negative undock angle did not shape the exit");

  const auto start = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch());
  const std::vector<Point> samples{{0, 0}, {0.25, 0}, {0.5, 0}, {0.75, 0}};
  Progress tracker(samples, 0, {{0, 0}, start, 0}, .12, .08, .5);
  require(tracker.observe({{.1, 0}, start + 250ms, 0}), "First tracking sample rejected");
  require(tracker.observe({{.24, 0}, start + 500ms, 0}) && tracker.confirmed() == 1, "First edge not verified");
  require(!tracker.observe({{.75, 0}, start + 550ms, 2}) && tracker.confirmed() == 1,
          "Impossible jump earned progress");
  require(!tracker.observe({{.5, 0}, start + 1s, 1}), "Lost continuity was revived");

  Progress resume(samples, 1, {{.25, 0}, start, 0}, .12, .08, .5);
  require(resume.observe({{.37, 0}, start + 250ms, 0}), "Resume observations rejected");
  require(resume.observe({{.49, 0}, start + 500ms, 0}) && resume.confirmed() == 2,
          "Original index was not preserved on resume");
  require(resume.observe({{.62, 0}, start + 750ms, 1}), "Second edge observation rejected");
  require(resume.observe({{.75, 0}, start + 1s, 1}) && resume.complete(), "Verified suffix did not finish");

  Progress bunched(samples, 0, {{0, 0}, start, 0}, .12, .08, .5);
  require(!bunched.observe({{.10, 0}, start + 1ms, 0}), "A one millisecond measurement jump earned progress");
  Progress sparse(samples, 0, {{0, 0}, start, 0}, .12, .08, .5);
  require(!sparse.observe({{.24, 0}, start + 1s, 0}), "A tracking gap earned progress");
  Progress crossing(samples, 0, {{0, 0}, start, 0}, .12, .08, .5);
  require(!crossing.observe({{.05, 0}, start + 200ms, 2}), "A later crossing edge earned progress");
  const std::vector<Point> dense{{0, 0}, {.1, 0}, {.2, 0}, {.3, 0}};
  Progress parallel(dense, 0, {{0, .045}, start, 0}, .09, .08, .5);
  require(parallel.observe({{.095, .045}, start + 200ms, 1}) && parallel.confirmed() == 0,
          "A nearby parallel swath was credited before crossing the sample");
  require(parallel.observe({{.115, .044}, start + 250ms, 1}) && parallel.confirmed() == 1,
          "Interpolated lateral crossing of an in-corridor sample was missed");
  require(parallel.observe({{.21, .044}, start + 450ms, 2}) && parallel.confirmed() == 2,
          "Normal-plane tracking lost continuity at the following sample");

  const std::vector<Point> rounded{{0, 0}, {.02, 0}, {.04, .002}, {.06, .005}, {.08, .01}, {.10, .016}};
  Progress multi_vertex(rounded, 0, {{0, 0}, start, 0}, .12, .08, .5);
  require(multi_vertex.observe({{.066, .006}, start + 175ms, 3}) && multi_vertex.confirmed() == 3,
          "Ordered independent crossings on a dense rounded outline were lost");
  require(!multi_vertex.observe({{.20, .20}, start + 200ms, 5}) && multi_vertex.confirmed() == 3,
          "A distant pose advanced the dense outline");

  const std::vector<Point> short_endpoint{{0., 0.}, {.025, 0.}, {.05, 0.}};
  Progress short_final(short_endpoint, 0, {{0., 0.}, start, 0}, .12, .08, .5);
  require(short_final.observe({{.025, 0.}, start + 100ms, 1}) && short_final.confirmed() == 1,
          "The dense predecessor was not verified");
  require(short_final.observe({{.026, 0.}, start + 150ms, 1}) && !short_final.complete(),
          "The end tolerance credited the final edge without travel");
  require(short_final.observe({{.047, 0.}, start + 250ms, 1}) && short_final.complete(),
          "Measured travel near a dense terminal sample did not finish");

  auto path = std::filesystem::temp_directory_path() / ("openmower-test-" + std::to_string(getpid()));
  struct Cleanup {
    std::filesystem::path path;
    /// Remove the temporary checkpoint and lock even when an assertion throws.
    ~Cleanup() {
      std::filesystem::remove_all(path);
    }
  } cleanup{path};

  const auto checkpoint_path = path / "mission.checkpoint";
  {
    const CheckpointLock lock(checkpoint_path);
    bool refused = false;
    try {
      const CheckpointLock second(checkpoint_path);
    } catch (const std::system_error&) {
      refused = true;
    }
    require(refused, "A second checkpoint owner bypassed the exclusive lock");
  }
  const CheckpointLock lock_after_close(checkpoint_path);

  require(read_checkpoint(checkpoint_path).job_id.empty(), "Missing checkpoint did not yield an empty job");
  Checkpoint cp;
  cp.job_id = "job id";
  cp.map_revision = "map revision";
  cp.plan_id = "plan:123";
  cp.segment = 3;
  cp.segment_id = "segment id";
  cp.confirmed = 22;
  cp.sample_id = "sample id";
  cp.pending_action = "follow_path:01234";
  cp.emergency_latched = true;
  cp.blade_rest_required = true;
  cp.skipped = true;
  write_checkpoint(checkpoint_path, cp);
  auto restored = read_checkpoint(checkpoint_path);
  require(restored.job_id == cp.job_id && restored.confirmed == 22 && restored.plan_id == cp.plan_id &&
              restored.segment_id == cp.segment_id && restored.sample_id == cp.sample_id &&
              restored.pending_action == cp.pending_action && restored.emergency_latched && restored.skipped,
          "Atomic checkpoint did not retain the progress, owner and latch");
  cp.confirmed = 23;
  write_checkpoint(checkpoint_path, cp);
  require(read_checkpoint(checkpoint_path).confirmed == 23, "A repeated checkpoint write failed");
  std::ofstream(checkpoint_path) << "invalid";
  bool rejected = false;
  try {
    read_checkpoint(checkpoint_path);
  } catch (const std::runtime_error&) {
    rejected = true;
  }
  require(rejected, "Corrupt checkpoint was treated as a fresh boot");
  require(digest("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
          "SHA-256 digest differs from its test vector");
}
