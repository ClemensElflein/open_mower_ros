#include "power.hpp"

#include <cmath>
#include <stdexcept>

namespace {
using namespace mower_comms;

/// Report the failing power invariant to the test runner.
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

/// Check voltage source priority and fallback when readings expire or become invalid.
void voltage_precedence(Clock::time_point now) {
  PowerReading board{.time = now, .battery_adc = 21, .battery_charger = 30,
      .contact_adc = 2, .contact_charger = 32, .charging_current = 0, .charger_enabled = true};
  const PackReading pack{now, 26};
  auto selected = battery_voltage(board, pack, now, false);
  require(selected.value == 21 && selected.source == PowerSource::BoardAdc,
      "ADC undervoltage lost to a contradictory smart pack or charger reading");
  auto contact = contact_voltage(board, now, false);
  require(contact.value == 2 && contact.source == PowerSource::BoardAdc, "charger voltage overrode valid ADC contact evidence");
  require(!charging(board, now), "charger enable by itself was treated as charging");

  board.battery_adc = board.contact_adc = 0;
  board.charging_current = 0.3;
  selected = battery_voltage(board, pack, now, false);
  require(selected.value == 26 && selected.source == PowerSource::SmartPack, "finite zero ADC hid live smart-pack voltage");
  board.time = now + 2s;
  require(battery_voltage(board, pack, now + 2s, false).time == pack.time,
      "fresh power callback refreshed the older smart-pack voltage timestamp");
  board.time = now;
  require(contact_voltage(board, now, false).value == 32, "finite zero ADC hid charger contact voltage");
  require(charging(board, now), "valid measured charger current was ignored");
  require(!charging(board, now + 3s) && !valid_voltage(contact_voltage(board, now + 3s, false).value),
      "stale charger observation remained usable");

  board.time = now + 5s;
  selected = battery_voltage(board, pack, now + 5s - 1ns, false);
  require(selected.value == 26 && selected.source == PowerSource::SmartPack, "pack expired before 5 seconds");
  selected = battery_voltage(board, pack, now + 5s, false);
  require(selected.value == 30 && selected.source == PowerSource::Charger, "expired smart pack hid fresh charger fallback");
  selected = battery_voltage(board, {now + 5s, -5}, now + 5s, false);
  require(selected.value == 30 && selected.source == PowerSource::Charger, "negative smart-pack voltage masked the charger");
  selected = battery_voltage(board, {now + 5s, 0}, now + 5s, false);
  require(selected.value == 30, "zero smart-pack voltage masked the charger");

  board.battery_charger = 0;
  require(!valid_voltage(battery_voltage(board, {now + 5s, NAN}, now + 5s, false).value), "missing sensors produced voltage evidence");
  board.battery_adc = 19;
  board.contact_adc = 14;
  require(battery_voltage(board, {now + 5s, 28}, now + 5s, true).value == 19 && contact_voltage(board, now + 5s, true).value == 14,
      "legacy board ADC-only samples were not kept");
  board.battery_adc = board.contact_adc = 0;
  board.battery_charger = board.contact_charger = 30;
  require(!valid_voltage(battery_voltage(board, {now + 5s, 28}, now + 5s, true).value) &&
      !valid_voltage(contact_voltage(board, now + 5s, true).value), "V1 filled a missing ADC value with an unsupported source");
}

/// Verify the sustained low-voltage window and immediate threshold behavior.
void voltage_window(Clock::time_point now) {
  BatteryGuard condition(21.5, 23, 28);
  const auto status = [&](double volts, Clock::duration age) { return condition.update({volts, PowerSource::BoardAdc}, now + age); };
  require(!status(24, 0s).low, "healthy value marked low");
  require(!status(22, 3s).low && !status(22, 10s).low && !status(22, 20s).low,
      "brief droop caused a low voltage hold although the 20 second maximum was healthy");
  require(!status(22, 39s).low && status(22, 40s).low && status(22, 41s).low, "sustained droop was not detected or held");
  require(!status(23, 42s).low, "recovery at the empty threshold did not release the filtered hold");
  const auto critical = status(21, 43s);
  require(critical.critical && critical.low, "critical voltage waited for the droop window");
  require(!status(21.5, 44s).critical, "critical threshold comparison was inclusive");
  require(!status(28, 45s).full && status(28.1, 46s).full, "full voltage threshold was not strictly exceeded");
  condition.reset();
  require(!status(22, 60s).low && !status(NAN, 76s).low && !status(22, 80s).low && !status(22, 98s).low,
      "an unknown-voltage gap was counted as sustained droop across observations");
  require(status(22, 100s).low, "fresh sustained low voltage did not establish a new window");
}

/// Ensure charger faults discard cached values while preserving independent sensors.
void charger_fault(Clock::time_point now) {
  for (const auto* failure : {"Charger Not Found", "Comms Error"}) {
    PowerReading failed{.time = now, .battery_adc = 26.4, .battery_charger = 29.0,
        .contact_charger = 31.0, .charging_current = 2.0, .percentage = 0.9,
        .charger_enabled = true, .charger_enabled_valid = true, .dcdc_input_current = 0.4,
        .charger_input_current = 0.7, .charging_status = failure};
    discard_failed_charger(failed);
    require(std::isnan(failed.battery_charger) && std::isnan(failed.contact_charger) &&
        std::isnan(failed.charging_current) && std::isnan(failed.percentage) &&
        std::isnan(failed.charger_input_current) && !failed.charger_enabled_valid,
        "an explicit charger fault retained a charger IC sample");
    require(failed.dcdc_input_current == 0.4 && battery_voltage(failed, PackReading{now, 26}, now, false).value == 26.4,
        "charger fault did not preserve the independent board ADC or DC/DC observation");
    require(!valid_voltage(contact_voltage(failed, now, false).value) && !charging(failed, now),
        "cached charger IC values produced contact or charging");
    failed.battery_adc = NAN;
    require(battery_voltage(failed, PackReading{now, 26}, now, false).source == PowerSource::SmartPack,
        "smart pack voltage disappeared with the charger fault");
  }
}

/// Check that identity RPCs cannot cross pack replacement or disconnection.
void pack_generations(Clock::time_point now) {
  PackEpoch pack;
  require(!pack.request(now), "unclaimed pack yielded an identity request");
  pack.claim(true);
  require(!pack.request(now), "claim without telemetry yielded an identity request");
  pack.observe(24, now);
  const auto pack_a = pack.request(now);
  require(pack_a && pack.accepts(*pack_a, now + 4999ms), "fresh pack A identity rejected");
  pack.claim(false);
  pack.claim(true);
  pack.observe(27, now + 1s);
  const auto pack_b = pack.request(now + 1s);
  require(pack_b && *pack_b != *pack_a && !pack.accepts(*pack_a, now + 1s), "delayed pack A RPC survived a reclaim with fresh pack B data");
  require(pack.accepts(*pack_b, now + 1s), "pack B identity rejected");
  require(!pack.request(now + 6s), "pack identity request used expired telemetry");
  require(pack.observe(25, now + 6s), "fresh telemetry after silence did not advance generation");
  const auto pack_c = pack.request(now + 6s);
  require(pack_c && !pack.accepts(*pack_b, now + 6s), "RPC result from before a telemetry gap was accepted");
  require(pack.observe(0, now + 7s) && !pack.accepts(*pack_c, now + 7s), "zero voltage kept old identity current");
}
/// Verify identity confirmation, replacement and expiry without successful refreshes.
void pack_identity_lifetime(Clock::time_point now) {
  PackEpoch pack;
  PackIdentity identity;
  pack.claim(true);
  pack.observe(24, now);
  const auto original = pack.request(now);
  require(original && identity.confirm("pack A", now) == PackIdentity::Result::Publish && identity.value() == "pack A",
      "initial live pack identity unavailable");
  pack.observe(24, now + 1s);
  require(pack.accepts(*original, now + 1s) && identity.confirm("pack B", now + 1s) == PackIdentity::Result::RequireSample,
      "replacement identity was accepted without a new observation");
  pack.replacement(now + 1s);
  pack.observe(24, now + 999ms);
  require(identity.value().empty() && !pack.request(now + 2s), "late subscriber could see B before a new voltage frame");
  require(identity.value().empty() && !pack.request(now + 7s), "silent replacement remained identified despite no new telemetry");
  pack.observe(28, now + 8s);
  const auto replacement = pack.request(now + 8s);
  require(replacement && *replacement != *original && !pack.accepts(*original, now + 8s) &&
      identity.confirm("pack B", now + 8s) == PackIdentity::Result::Publish && identity.value() == "pack B",
      "same replacement was not confirmed after a fresh sample");
  for (int seconds = 9; seconds < 13; ++seconds) {
    pack.observe(28, now + std::chrono::seconds(seconds));
    // The device identity RPC failed. Only successful replies renew this TTL.
    require(!identity.expire(now + std::chrono::seconds(seconds)), "identity expired early");
  }
  pack.observe(28, now + 13s);
  require(pack.request(now + 13s) && identity.expire(now + 13s) && identity.value().empty(),
      "continued voltage telemetry kept an identity alive across repeated RPC failures");
  require(identity.confirm("pack C", now + 14s) == PackIdentity::Result::RequireSample && identity.value().empty(),
      "expired identity lost the replacement confirmation boundary");
}

}  // namespace

/// Run the power selection, filtering and smart battery checks.
int main() {
  const auto now = Clock::now();
  voltage_precedence(now);
  voltage_window(now);
  charger_fault(now);
  pack_generations(now);
  pack_identity_lifetime(now);
}
