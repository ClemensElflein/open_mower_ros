#include "gps.hpp"
#include "command_wire.hpp"
#include "hardware.hpp"
#include "vesc_driver/vesc_packet.h"
#include "gps_fixture.hpp"

#include <fcntl.h>
#include <pty.h>
#include <unistd.h>

#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace openmower::v1;

/// Throw with the failing serial protocol expectation.
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

/// Wrap a short VESC test payload with a length, CRC and terminator.
std::vector<uint8_t> vesc_frame(Bytes body) {
  std::vector<uint8_t> frame{2, static_cast<uint8_t>(body.size())};
  frame.insert(frame.end(), body.begin(), body.end());
  vesc_driver::VescFrame::CRC crc;
  crc.process_bytes(body.data(), body.size());
  frame.push_back(static_cast<uint8_t>(crc.checksum() >> 8));
  frame.push_back(static_cast<uint8_t>(crc.checksum()));
  frame.push_back(3);
  return frame;
}

/// Check the mini controller's firmware handshake, feedback conversion and duty bytes via a PTY.
void mini() {
  int master = -1, slave = -1;
  char path[128]{};
  require(::openpty(&master, &slave, path, nullptr, nullptr) == 0, "mini pseudoterminal");
  ::fcntl(master, F_SETFL, O_NONBLOCK);
  Esc esc(EscConfig{.port = path, .kind = EscKind::mini, .motor_pole_pairs = 7});
  esc.read(Clock::now(), 0ms);
  const auto receive = [&] {
    std::array<uint8_t, 256> response{};
    const auto length = ::read(master, response.data(), response.size());
    require(length > 0, "missing mini UART command");
    return std::vector<uint8_t>(response.begin(), response.begin() + length);
  };
  const uint8_t version_request[]{COMM_FW_VERSION};
  require(receive() == vesc_frame(version_request), "mini firmware request wire format");
  const uint8_t version_reply[]{COMM_FW_VERSION, 5, 3};
  const auto version = vesc_frame(version_reply);
  require(::write(master, version.data(), version.size()) == static_cast<ssize_t>(version.size()), "mini firmware reply");
  esc.read(Clock::now(), 0ms);
  std::array<uint8_t, 54> values{};
  values[0] = COMM_GET_VALUES;
  values[TEMP_MOS + 1] = 220;
  values[DUTY_NOW] = 0xfe; values[DUTY_NOW + 1] = 0xd4;  // -300 / 1000
  values[ERPM] = 0xff; values[ERPM + 1] = 0xff;
  values[ERPM + 2] = 0xe4; values[ERPM + 3] = 0xa8;  // -7000 electrical RPM
  values[TACHOMETER_ABS + 3] = 9;
  const auto telemetry = vesc_frame(values);
  require(::write(master, telemetry.data(), telemetry.size()) == static_cast<ssize_t>(telemetry.size()), "mini telemetry reply");
  esc.read(Clock::now(), 0ms);
  const auto feedback = esc.sample();
  require(feedback.fault == 0 && feedback.firmware_major == 5 && feedback.firmware_minor == 3 &&
      feedback.temperature == 22 && feedback.reverse && feedback.rpm == -1000 && feedback.tacho == 9 &&
      feedback.duty == -0.3, "mini measured feedback");
  esc.write(Clock::now(), 0.3);
  const uint8_t target[]{COMM_SET_DUTY, 0, 0, 0x75, 0x30};
  const auto command = receive();
  const auto expected = vesc_frame(target);
  require(command.size() >= expected.size() && std::equal(expected.rbegin(), expected.rend(), command.rbegin()),
      "mini duty wire format");
  ::close(master);
  ::close(slave);
}

/// Add NMEA framing and the payload's hexadecimal XOR checksum.
std::string sentence(std::string payload) {
  uint8_t checksum{};
  for (const char c : payload) checksum ^= c;
  constexpr std::string_view hex = "0123456789ABCDEF";
  return "$" + payload + "*" + hex[checksum >> 4] + hex[checksum & 15] + "\r\n";
}

/// Check GGA and GST pairing, missing accuracy and UTC rollover.
void gps_uncertainty() {
  GpsFrames decoder;
  const auto now = Clock::now();
  const auto gga = [&](std::string time) {
    return sentence("GPGGA," + time + ",4807.038,N,01131.000,E,4,08,0.9,545.4,M,46.9,M,,");
  };
  const auto gst = [&](std::string time) { return sentence("GNGST," + time + ",0.3,1,1,0,0.15,0.22,0.32"); };
  const auto invalid = sentence("GPGST,123519.01,0.3,1,1,0,-0.15,0.22,0.32");
  const auto consume = [&](const std::string& line, Clock::time_point stamp) {
    return decoder.consume({reinterpret_cast<const uint8_t*>(line.data()), line.size()}, stamp);
  };
  require(!consume(gga("123519.00"), now), "GGA did not wait for contemporaneous GST");
  require(!consume(invalid, now + 30ms), "malformed GST contributed accuracy");
  const auto paired = consume(gst("123519.01"), now + 60ms);
  require(paired && paired->horizontal_accuracy == 0.22 && paired->vertical_accuracy == 0.32 && paired->captured == now,
      "fresh GST did not pair with GGA at its original capture time");
  require(!consume(gga("123519.00"), now + 2s), "duplicate GGA produced new evidence");
  require(!consume(gga("123518.00"), now + 2s), "reordered GGA produced new evidence");
  require(!consume(gst("123521.00"), now + 2100ms), "GST fabricated a position");
  const auto fresh = consume(gga("123521.00"), now + 2150ms);
  require(fresh && fresh->horizontal_accuracy == 0.22, "GST before GGA did not pair");
  require(!consume(gga("123522.00"), now + 3s), "GGA skipped the pairing window");
  const auto no_accuracy = decoder.consume({}, now + 3500ms);
  require(no_accuracy && no_accuracy->kind == "FIX" && std::isnan(no_accuracy->horizontal_accuracy) &&
      no_accuracy->captured <= now + 3s && !no_accuracy->velocity_valid,
      "standalone GGA invented accuracy/course or was restamped after the GST wait");
  require(!consume(gst("123522.00"), now + 4s), "GST republished a stale GGA");
  require(!consume(gga("123522.00"), now + 5s) && !decoder.consume({}, now + 5500ms), "late repeat escaped deduplication");
  decoder.reset();
  require(!consume(gga("235959.90"), now + 6s), "end-of-day GGA was not bounded for pairing");
  const auto before_midnight = consume(gga("000000.10"), now + 6200ms);
  require(before_midnight && before_midnight->receiver_millis == 86'399'900, "UTC day rollover dropped an epoch");
  const auto midnight = decoder.consume({}, now + 6700ms);
  require(midnight && midnight->receiver_millis == 100, "UTC day rollover did not advance");

  decoder.reset();
  require(!consume(gga("123519.00"), now + 8085ms), "first delayed GGA bypassed the GST wait");
  require(decoder.consume({}, now + 8500ms).has_value(), "first delayed GGA did not publish");
  require(!consume(gga("123520.00"), now + 9001ms), "single early GGA bypassed clock qualification");
  require(!consume(gga("123521.00"), now + 10001ms), "GGA bypassed the GST wait after clock correction");
  const auto calibrated_gga = decoder.consume({}, now + 10410ms);
  require(calibrated_gga && calibrated_gga->captured == now + 10001ms &&
      std::isnan(calibrated_gga->horizontal_accuracy), "NMEA did not recover its capture time without GST");
}

/// Verify NAV-PVT ordering through week rollover, delayed bursts and untimed cold starts.
void gps_pvt_epochs() {
  GpsFrames decoder;
  const auto now = Clock::now();

  const auto before_wrap = pvt(604'799'900);
  const auto first = decoder.consume(before_wrap, now);
  require(first && first->kind == "FIX" && first->captured == now, "first NAV-PVT fixed epoch lost");
  require(!decoder.consume(before_wrap, now + 2s), "duplicate NAV-PVT fixed epoch refreshed GPS");
  require(!decoder.consume(pvt(604'799'800), now + 2s), "reordered NAV-PVT fixed epoch refreshed GPS");
  require(!decoder.consume(pvt(0), now + 2s), "held in-order NAV-PVT crossing week rollover refreshed GPS");
  std::vector<uint8_t> burst;
  const auto append = [&](const auto& frame) { burst.insert(burst.end(), frame.begin(), frame.end()); };
  append(pvt(100));
  append(pvt(200));
  require(!decoder.consume(burst, now + 2s), "a burst of ordered old epochs moved the receiver time reference");
  burst.clear();
  append(pvt(300));
  append(pvt(1900));
  append(pvt(400));
  const auto wrap = decoder.consume(burst, now + 2050ms);
  require(wrap && wrap->receiver_millis == 1900 && wrap->kind == "FIX" && wrap->captured == now + 2s,
      "fresh GPS week rollover did not recover through a burst at the original capture time");
  require(!decoder.consume(before_wrap, now + 2100ms), "expired GPS week epoch was accepted after rollover");
  require(!decoder.consume(pvt(5000), now + 2110ms), "a future NAV-PVT epoch reset the clock");
  const auto invalid = decoder.consume(pvt(2100, false), now + 2210ms);
  require(invalid && invalid->kind == "NOFIX" && std::isnan(invalid->position[0]), "invalid receiver position was presented as fixed");
  require(!decoder.consume(pvt(2100, false), now + 3s), "replayed invalid receiver epoch refreshed status");
  decoder.reset();
  const auto cold = decoder.consume(pvt(0, false), now + 5s);
  require(cold && cold->kind == "NOFIX", "first cold receiver did not report NOFIX");
  require(!decoder.consume(pvt(0, false), now + 5100ms), "untimed cold receiver refreshed NOFIX");
  require(decoder.consume(pvt(452'000'000), now + 5200ms).has_value(), "cold receiver's untimed NOFIX poisoned first actual fix");
  require(!decoder.consume(pvt(604'800'000), now + 5300ms), "invalid receiver time of week accepted");
  decoder.reset();
  burst.clear();
  append(pvt(1000));
  append(pvt(1100));
  append(pvt(900));
  const auto newest = decoder.consume(burst, now + 6s);
  require(newest && newest->receiver_millis == 1100 && newest->captured == now + 6s,
      "receiver reopen did not anchor to the newest valid epoch of the first batch");
  require(decoder.consume(pvt(1200), now + 6100ms).has_value(), "valid sample after initial batch rejected");
}

/// Check that only corroborated early samples can correct a provisional receiver clock.
void gps_pvt_startup_phase() {
  GpsFrames decoder;
  const auto now = Clock::now();
  require(decoder.consume(pvt(0), now + 85ms).has_value(), "delayed first receiver frame was lost");
  require(!decoder.consume(pvt(100), now + 101ms), "one early sample changed the startup phase");
  require(!decoder.consume(pvt(100), now + 120ms), "duplicate early sample confirmed itself");
  require(!decoder.consume(pvt(2100), now + 150ms), "oversized future jump changed the startup phase");
  for (uint32_t epoch = 200; epoch < 6000; epoch += 100) {
    const auto arrival = now + std::chrono::milliseconds(epoch + 1);
    const auto fix = decoder.consume(pvt(epoch), arrival);
    require(fix && fix->captured == arrival, "normal receiver cadence could not recover from the delayed first frame");
  }
  require(!decoder.consume(pvt(6000), now + 7900ms), "a 1.9-second-old ordered epoch moved the capture reference");
  const auto current = decoder.consume(pvt(7900), now + 7901ms);
  require(current && current->captured == now + 7901ms, "live stream did not recover after old evidence");

  decoder.reset();
  require(decoder.consume(pvt(0), now).has_value(), "first frame after reopen was lost");
  require(!decoder.consume(pvt(200), now + 100ms), "single future outlier escaped clock qualification");
  const auto ordinary = decoder.consume(pvt(100), now + 110ms);
  require(ordinary && ordinary->captured == now + 100ms, "future outlier altered the next genuine timestamp");
  require(decoder.consume(pvt(200), now + 200ms).has_value(), "second ordinary fix did not establish the phase");
  require(!decoder.consume(pvt(400), now + 300ms), "first future epoch passed an established phase");
  require(!decoder.consume(pvt(500), now + 400ms), "a future epoch pair moved an established phase");
  const auto after_outliers = decoder.consume(pvt(300), now + 410ms);
  require(after_outliers && after_outliers->captured <= now + 301ms, "future pairs displaced the true capture time");

  decoder.reset();
  require(decoder.consume(pvt(0), now + 85ms).has_value(), "delayed first frame was lost before a quiet gap");
  require(!decoder.consume(pvt(100), now + 101ms), "one pre-gap observation moved the phase");
  require(!decoder.consume(pvt(6000), now + 6001ms), "an expired early observation confirmed a phase adjustment");
  const auto after_gap = decoder.consume(pvt(6100), now + 6101ms);
  require(after_gap && after_gap->captured == now + 6101ms, "quiet gap prevented startup phase correction");
}

/// Test command deadlines for local and offset clocks across heartbeat renewal.
void command_ages() {
  const auto now = Clock::now();
  const auto stamp = [](Clock::time_point point) {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(point.time_since_epoch()).count());
  };
  CommandWireClock local(true);
  require(local.heartbeat(stamp(now), now), "fresh local heartbeat");
  require(local.issued(stamp(now + 20ms), now + 30ms).has_value(), "fresh local command");
  require(!local.issued(stamp(now + 20ms), now + 300ms), "held local command");
  require(local.heartbeat(stamp(now + 1s), now + 1s), "local rearm heartbeat");
  require(!local.issued(stamp(now + 20ms), now + 1010ms), "old command after local rearm");
  CommandWireClock remote;
  auto shifted = now - 2s;
  require(remote.heartbeat(stamp(shifted), now), "different remote monotonic epoch");
  require(remote.issued(stamp(shifted + 10ms), now + 20ms).has_value(), "fresh remote command");
  require(!remote.issued(stamp(shifted + 10ms), now + 300ms), "held remote command");
}

/// Run the serial fixtures and check framing, checksum rejection and wheel aiding bytes.
int main() {
  mini();
  gps_uncertainty();
  gps_pvt_epochs();
  gps_pvt_startup_phase();
  command_ages();
  const auto esf = ubx_wheel_ticks(0x12345678, 42, true, 314, false);
  require(esf[0] == 0xb5 && esf[1] == 0x62 && esf[2] == 0x10 && esf[3] == 0x02 && esf[4] == 16 &&
      esf[6] == 0x78 && esf[9] == 0x12 && esf[14] == 42 && esf[16] == 0x80 && esf[17] == 8 &&
      esf[18] == 58 && esf[19] == 1 && esf[21] == 9 && esf[22] == 0x2c && esf[23] == 0x3e,
      "legacy UBX wheel-tick aid framing");
  const ll_heartbeat heartbeat{PACKET_ID_LL_HEARTBEAT, 1, 0, 0};
  const auto encoded = encode_packet(heartbeat);
  CobsFrames frames;
  require(frames.consume(Bytes(encoded).first(3)).empty(), "partial COBS frame decoded");
  const auto result = frames.consume(Bytes(encoded).subspan(3));
  require(result.size() == 1 && result.front().size() == sizeof(heartbeat) &&
      result.front()[0] == PACKET_ID_LL_HEARTBEAT && result.front()[1] == 1, "heartbeat framing");
  auto corrupt = encoded;
  corrupt[2] ^= 0x10;
  require(frames.consume(corrupt).empty() && frames.errors() == 1, "bad CRC accepted");

  GpsFrames gps;
  std::string nmea = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
  const Bytes line{reinterpret_cast<const uint8_t*>(nmea.data()), nmea.size()};
  require(!gps.consume(line.first(23)), "partial NMEA accepted");
  const auto mark = Clock::now();
  require(!gps.consume(line.subspan(23), mark), "GGA did not wait for GST");
  const auto fix = gps.consume({}, mark + 400ms);
  require(fix && fix->kind == "SINGLE" && std::abs(fix->position[0] - 48.1173) < 1e-6 &&
      std::abs(fix->position[2] - 592.3) < 1e-6, "GGA projection");
  nmea[24] = '9';
  require(!gps.consume(line), "bad NMEA checksum accepted");
}
