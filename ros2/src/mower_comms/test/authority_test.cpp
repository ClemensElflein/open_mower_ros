#include "authority.hpp"
#include "panel_actions.hpp"
#include "wire_peer.hpp"

#include <unistd.h>
#include <cmath>
#include <stdexcept>

using namespace mower_comms;
void check(bool value) { if (!value) throw std::runtime_error("authority invariant failed"); }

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
  check(panel_action("mower_logic:idle/start_mowing", "idle") == "StartMowing");
  check(panel_action("mower_logic:mowing/continue", "paused") == "Resume");
  check(panel_action("mower_logic:mowing/abort_mowing", "mowing") == "Dock");
  check(panel_action("mower_logic:mowing/pause", "mowing") == "Pause");
  check(panel_action("mower_logic:mowing/skip_area", "mowing") == "SkipArea");
  check(panel_action("mower_logic:mowing/skip_path", "mowing") == "SkipSegment");
  check(panel_action("mower_logic/reset_emergency", "emergency") == "AcknowledgeEmergency");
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
  BladeDirectionGuard direction;
  const auto neutral = [&](Clock::time_point from, Clock::time_point until) {
    for (auto ts = from; ts <= until; ts += 50ms) direction.observe_output({}, true, ts, ts);
  };
  check(!direction.allow(false, 0, arrival, arrival));
  neutral(arrival, arrival + 1500ms);
  check(direction.allow(false, 0, arrival + 1550ms, arrival + 1550ms));
  direction.observe_output({.blade = true}, true, arrival + 1550ms, arrival + 1550ms);
  const auto reversal = arrival + 1600ms;
  check(!direction.allow(true, 0, arrival + 1550ms, reversal));
  for (auto elapsed = 0ms; elapsed <= 1500ms; elapsed += 50ms) {
    // The blade ran forward, but each transport packet carries the same
    // old zero measured before forward duty was sent.
    direction.observe_output({}, true, reversal + elapsed, reversal + elapsed);
    check(!direction.allow(true, 0, reversal + elapsed, reversal + elapsed));
  }
  check(!direction.allow(true, 0, reversal + 1500ms, reversal + 1550ms));
  check(!direction.allow(true, 800, reversal + 1550ms, reversal + 1550ms));
  check(!direction.allow(true, NAN, reversal + 1550ms, reversal + 1550ms));
  check(direction.allow(true, 0, reversal + 1550ms, reversal + 1550ms));
  direction.observe_output({.blade = true, .reverse_blade = true}, false, reversal + 1550ms, reversal + 1550ms);
  check(!direction.allow(true, 0, reversal + 1580ms, reversal + 1580ms));
  neutral(reversal + 1600ms, reversal + 3100ms);
  check(direction.allow(true, 0, reversal + 3150ms, reversal + 3150ms));
  direction.observe_output({.blade = true, .reverse_blade = true}, true, reversal + 3150ms, reversal + 3150ms);
  check(direction.allow(true, 800, reversal + 3200ms, reversal + 3200ms));
  direction.reset();
  check(!direction.allow(true, 0, reversal + 3250ms, reversal + 3250ms));
  neutral(reversal + 3250ms, reversal + 4650ms);
  direction.observe_output({}, false, reversal + 4650ms, reversal + 4700ms);
  check(!direction.allow(true, 0, reversal + 4800ms, reversal + 4800ms));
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
  check(authority.target(now + 251ms).linear == 0);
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
