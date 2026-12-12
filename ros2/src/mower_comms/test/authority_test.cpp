#include "authority.hpp"
#include "panel_actions.hpp"
#include "v2_firmware.hpp"
#include "wire_peer.hpp"

#include <unistd.h>
#include <cmath>
#include <stdexcept>

using namespace mower_comms;
/// Fail the test if a command, emergency or peer invariant is violated.
void check(bool value) { if (!value) throw std::runtime_error("authority invariant failed"); }

/// Exercise lease epochs, persistent emergencies, command expiry and blade direction timing.
int main() {
  wire::PeerGate peers;
  const wire::Endpoint source{1, 2000};
  const wire::Endpoint foreign{2, 2000};
  const auto arrival = Clock::now();
  peers.allow(1);
  check(!peers.receive(1, source, true, 10, 1000, arrival));
  check(peers.send(1, source, true, arrival));
  check(!peers.receive(1, foreign, true, 10, 1000, arrival));
  check(!peers.receive(1, {1, 2001}, true, 10, 1000, arrival));
  check(peers.receive(1, source, true, 10, 1000, arrival));
  check(peers.receive(1, source, false, 12, 2000, arrival + 1ms));
  check(!peers.receive(1, source, false, 12, 2000, arrival + 2ms));
  check(!peers.receive(1, source, false, 11, 1500, arrival + 2ms));
  check(!peers.receive(1, foreign, false, 13, 3000, arrival + 2ms));
  peers.revoke(1);
  check(!peers.receive(1, source, false, 13, 3000, arrival + 2ms));
  check(peers.send(1, source, true, arrival + 2ms));
  check(!peers.receive(1, source, true, 10, 1000, arrival + 2ms));
  check(peers.receive(1, source, true, 14, 4000, arrival + 3ms));
  check(!peers.receive(1, source, false, 13, 3000, arrival + 4ms));
  check(peers.receive(1, source, false, 15, 5000, arrival + 4ms));
  check(peers.send(2, source, true, arrival));
  check(peers.receive(2, source, true, 65535, UINT32_MAX - 100, arrival));
  check(peers.receive(2, source, false, 0, 100, arrival + 1ms));
  check(peers.send(3, source, true, arrival));
  check(peers.receive(3, source, true, 20, 1'000'000, arrival + 2ms));
  Clock::time_point evidence_time;
  check(peers.receive(3, source, false, 21, 1'020'000, arrival + 22ms, &evidence_time));
  check(evidence_time <= arrival + 22ms && evidence_time >= arrival + 19ms);
  check(!peers.receive(3, source, false, 22, 1'040'000, arrival + 1842ms, &evidence_time));
  check(!peers.receive(3, {1, 2001}, false, 23, 2'840'000, arrival + 1842ms, &evidence_time));
  check(peers.receive(3, source, false, 23, 2'840'000, arrival + 1842ms, &evidence_time));
  check(evidence_time >= arrival + 1838ms);
  check(peers.send(4, source, true, arrival));
  check(peers.receive(4, source, true, 1, 1000, arrival + 1ms));
  check(peers.receive(4, source, false, 2, 20'000, arrival + 200ms, &evidence_time));
  check(evidence_time < arrival + 30ms);  // Arrived after an ack but was sent before it.

  wire::PeerGate gps;
  gps.allow(1, 6);
  // Sender/host steady epochs differ, and sender uptime wraps its low word.
  constexpr uint64_t sender = (uint64_t{1} << 32) - 30'000;
  check(gps.send(6, source, true, arrival));
  check(gps.receive(6, source, true, 50, sender, arrival + 2ms));
  check(gps.receive(6, source, false, 51, static_cast<uint32_t>(sender + 100'000), arrival + 102ms));
  // A sensor capture may precede the previous transport heartbeat.
  check(gps.receive(6, source, false, 52, sender + 40'000, arrival + 340ms, &evidence_time, true));
  check(evidence_time >= arrival + 39ms && evidence_time <= arrival + 41ms);
  check(!gps.receive(6, source, false, 53, sender + 40'000, arrival + 350ms, &evidence_time, true));
  check(!gps.receive(6, source, false, 54, sender + 140'000, arrival + 2s, &evidence_time, true));
  check(gps.receive(6, source, false, 55, static_cast<uint32_t>(sender + 2'000'000), arrival + 2s));
  check(gps.receive(6, source, false, 56, sender + 1'950'000, arrival + 2s, &evidence_time, true));
  check(evidence_time >= arrival + 1949ms && evidence_time <= arrival + 1951ms);
  check(panel_context("Cutting") == "mowing" && panel_context("DockApproach") == "docking" &&
      panel_context("Ready") == "idle" && panel_context("Recording") == "area_recording");
  check(panel_action("StartMowing", "idle") == "StartMowing");
  check(panel_action("Resume", "paused") == "Resume");
  check(panel_action("Dock", "mowing") == "Dock");
  check(panel_action("Pause", "mowing") == "Pause");
  check(panel_action("SkipArea", "mowing") == "SkipArea");
  check(panel_action("SkipSegment", "mowing") == "SkipSegment");
  check(panel_action("AcknowledgeEmergency", "emergency") == "AcknowledgeEmergency");
  check(panel_action("v1/s1", "idle") == "StartRecording" && panel_action("v1/s1", "mowing") == "Pause");
  check(panel_action("v1/home", "area_recording") == "DiscardRecording");
  for (const auto* recovery : {"RecoveryBackup", "RecoveryForward"}) {
    const auto context = panel_context(recovery);
    check(context == "mowing");
    check(panel_action("v1/s1", context) == "Pause" && panel_action("v1/home", context) == "Dock");
  }
  check(panel_action("v1/start", "emergency").empty());
  const auto unknown = observe_emergency(0x8000, 0x4, 0x100, 1, true);
  check(unknown.known && unknown.active);
  const auto no_evidence = observe_emergency(0x8000, 0x4, 0x100, 1, false);
  check(!no_evidence.known && !no_evidence.active);
  const auto native_hold = blade_timing(true, "openmower-v1-bridge/1.0.0", "YardForce");
  const auto v2_hold = blade_timing(false, "v1.5.0-9-g1193063", "YardForce");
  check(native_hold && native_hold->power_hold + native_hold->rpm_delay == 1500ms);
  check(v2_hold && v2_hold->power_hold + v2_hold->rpm_delay == 14s);
  for (const auto* release : {"v1.4.0", "v1.4.1", "v1.4.2", "v1.4.3", "v1.5.0"}) {
    check(blade_timing(false, release, "YardForce") == v2_hold);
    check(v2_firmware::wheel_yaw(release, "YardForce") == v2_firmware::WheelYaw::HalfWheelSpeedDifference);
  }
  const auto sim = blade_timing(false, "1.0.0-simulation", "Simulation");
  check(sim && sim->rpm_delay == 100ms);
  check(blade_timing(false, "1.1.0-simulation", "Simulation") == sim);
  check(v2_firmware::wheel_yaw("1.0.0-simulation", "Simulation") == v2_firmware::WheelYaw::RadiansPerSecond);
  check(v2_firmware::wheel_yaw("1.1.0-simulation", "Simulation") == v2_firmware::WheelYaw::HalfWheelSpeedDifference);
  check(v2_firmware::wheel_yaw("v1.5.0-9-g1193063", "YardForce") == v2_firmware::WheelYaw::HalfWheelSpeedDifference);
  check(v2_firmware::wheel_yaw("v1.5.0-9-g1193063-dirty", "YardForce") == v2_firmware::WheelYaw::Unknown);
  check(v2_firmware::wheel_yaw("1.1.0-simulation", "YardForce") == v2_firmware::WheelYaw::Unknown);
  check(!blade_timing(false, "unknown", "YardForce"));
  check(!blade_timing(false, "v1.4.3-custom", "YardForce"));
  check(!blade_timing(false, "v1.5.0-9-g1193063-dirty", "YardForce"));
  check(!blade_timing(false, "v1.5.1", "YardForce"));
  BladeDirectionGuard direction;
  direction.start_session(arrival, *v2_hold);
  check(!direction.allow(false, 0, arrival, arrival));
  check(!direction.allow(false, 0, arrival + 14s, arrival + 14s));
  const auto forward = arrival + 14050ms;
  check(direction.allow(false, 0, forward, forward));
  direction.observe_output({.blade = true}, forward);
  check(direction.allow(false, 1000, forward + 50ms, forward + 50ms));

  // Every neutral request is lost, even though the UDP API reports success.
  // The ESC is stalled and reliably measures zero while firmware retains
  // forward duty until the watchdog's next 500 ms tick.
  bool firmware_forward = true;
  const auto send_neutral = [](const Target& target) {
    check(!target.blade);
    return true;
  };
  const auto last_attempt = forward + 50ms;
  direction.observe_output({.blade = true}, last_attempt);
  for (auto elapsed = 50ms; elapsed <= 14s; elapsed += 50ms) {
    const auto now = last_attempt + elapsed;
    const Target neutral;
    check(send_neutral(neutral));
    direction.observe_output(neutral, now);
    if (elapsed > 10500ms) firmware_forward = false;
    check(!direction.allow(true, 0, now, now));
    check(!direction.stopped(0, now, last_attempt + 50ms, now));
    if (elapsed < 10500ms) check(firmware_forward);
  }
  check(!firmware_forward);
  const auto reverse = last_attempt + 14050ms;
  check(!direction.allow(true, 0, last_attempt + 14s, reverse));
  check(!direction.allow(true, 800, reverse, reverse));
  check(!direction.allow(true, NAN, reverse, reverse));
  check(direction.allow(true, 0, reverse, reverse));
  // A new aggregate report can still contain the ESC's pre-stop zero.
  // Rest needs a measurement beyond both the watchdog and this off request.
  const auto off_request = reverse + 50ms;
  check(!direction.stopped(0, reverse, off_request, off_request));
  check(!direction.stopped(0, off_request + 1s, off_request, off_request + 1s));
  check(direction.stopped(0, off_request + 1050ms, off_request, off_request + 1050ms));
  check(!direction.measured_after(off_request + 500ms, off_request, off_request + 500ms));
  check(direction.measured_after(off_request + 1050ms, off_request, off_request + 1050ms));
  direction.observe_output({.blade = true, .reverse_blade = true}, reverse);

  // The previous process or lease may have left nonzero duty. Even the
  // remembered direction needs new standstill evidence after a new session.
  const auto reclaim = reverse + 50ms;
  direction.start_session(reclaim, *v2_hold);
  check(!direction.allow(true, 0, reclaim, reclaim));
  check(!direction.allow(true, 0, reclaim + 14s, reclaim + 15s));
  check(direction.allow(true, 0, reclaim + 14500ms, reclaim + 14500ms));
  direction.start_session(reclaim, *native_hold);
  check(direction.allow(true, 0, reclaim + 1550ms, reclaim + 1550ms));
  TemperatureGuard motor;
  check(motor.update(72, arrival, arrival, 70, 40, 1s) == true);
  check(motor.update(62, arrival + 100ms, arrival + 100ms, 70, 40, 1s) == true);
  check(!motor.update(62, arrival + 100ms, arrival + 1200ms, 70, 40, 1s) && motor.hot());
  check(motor.update(40, arrival + 1200ms, arrival + 1200ms, 70, 40, 1s) == false);
  const auto file = std::filesystem::temp_directory_path() / ("mower-authority-" + std::to_string(getpid()));
  std::filesystem::remove(file);
  const auto now = Clock::now();
  const Evidence ready{true, true, false, false, true, true, now};
  Authority disabled(file, false);
  disabled.update(ready, now);
  check(!disabled.drive_ready());
  Authority authority(file, true);
  authority.update(ready, now);
  const std::string session = authority.session();
  check(authority.command(session, 1, {.linear = 0.2, .blade = true}, now, now));
  check(authority.target(now + 100ms).blade);
  check(!authority.command(session, 1, {.linear = 0.2, .blade = true}, now, now + 200ms));
  check(authority.target(now + 250ms - 1ns).blade);
  check(authority.target(now + 250ms).linear == 0);

  // The hardware snapshot can predate a permit accepted while the writer waits.
  const auto snapshot_time = now + 300ms;
  const auto issued = snapshot_time + 40ms;
  const auto accepted = issued + 100ms;
  const Target permit{.linear = 0.2, .blade = true, .blade_request_id = 42};
  check(!authority.command(session, 2, permit, accepted + 1ns, accepted));
  check(!authority.command(session, 2, permit, accepted - 250ms, accepted));
  check(authority.command(session, 2, permit, issued, accepted));
  check(authority.target(snapshot_time).blade_request_id == 0);
  check(authority.target(accepted - 1ns).linear == 0);
  const auto active = authority.target(accepted);
  check(active.linear == permit.linear && active.blade && active.blade_request_id == permit.blade_request_id);
  check(authority.target(issued + 250ms - 1ns).blade_request_id == permit.blade_request_id);
  const auto expired = authority.target(issued + 250ms);
  check(expired.linear == 0 && !expired.blade && expired.blade_request_id == 0);
  authority.invalidate();
  authority.update(ready, now);
  check(!authority.command(session, 2, {.linear = 0.2}, now, now));
  authority.update({true, true, true, true, true, true}, now);
  check(authority.latched() && !authority.drive_ready() && !authority.acknowledge(authority.session(), now));
  check(authority.storage_request() == true);
  authority.storage_complete(true, authority.persist(true), now);
  Authority restarted(file, true);
  restarted.update({true, true, false, true, true, true}, now);
  check(restarted.latched() && restarted.acknowledge(restarted.session(), now));
  const auto acknowledgement_session = restarted.session();
  check(restarted.clear_requested(now + 1ms) && !restarted.drive_ready());
  restarted.update(ready, now + 5ms);
  check(!restarted.storage_request() && restarted.latched());
  auto clear = ready;
  clear.emergency_sample = now + 10ms;
  restarted.update(clear, now + 10ms);
  check(restarted.storage_request() == false && restarted.latched());
  restarted.storage_complete(false, restarted.persist(false), now + 11ms);
  check(!restarted.latched() && restarted.drive_ready() && restarted.target(now + 11ms).linear == 0);
  check(restarted.session() == acknowledgement_session);
  check(!restarted.command(acknowledgement_session, 3, {.linear = 0.2}, now + 9ms, now + 12ms));
  check(restarted.command(acknowledgement_session, 4, {.linear = 0.2}, now + 12ms, now + 13ms));
  check(!std::filesystem::exists(file));
}
