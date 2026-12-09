#include "gps.hpp"
#include "hardware.hpp"
#include "vesc_driver/vesc_packet.h"

#include <fcntl.h>
#include <pty.h>
#include <unistd.h>

#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace openmower::v1;

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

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

int main() {
  mini();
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
  const auto fix = gps.consume(line.subspan(23));
  require(fix && fix->kind == "SINGLE" && std::abs(fix->position[0] - 48.1173) < 1e-6 &&
      std::abs(fix->position[2] - 592.3) < 1e-6, "GGA projection");
  nmea[24] = '9';
  require(!gps.consume(line), "bad NMEA checksum accepted");
}
