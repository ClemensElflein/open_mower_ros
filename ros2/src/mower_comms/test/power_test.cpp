#include "power.hpp"

#include <cmath>
#include <stdexcept>

namespace {
using namespace mower_comms;

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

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
}  // namespace

int main() {
  const auto now = Clock::now();
  voltage_precedence(now);
  voltage_window(now);
  pack_generations(now);
}
