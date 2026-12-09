#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace openmower::v1 {
using Clock = std::chrono::steady_clock;
using Bytes = std::span<const uint8_t>;

class SerialPort {
 public:
  SerialPort(std::string path, unsigned baudrate = 115200, bool allow_tcp = false);
  ~SerialPort();
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;
  bool connect(Clock::time_point now);
  void disconnect();
  Bytes read();
  bool write(Bytes data);
  bool open() const { return fd_ >= 0 && !connecting_; }
  bool configured() const { return !path_.empty(); }
  unsigned generation() const { return generation_; }
  int error() const { return error_; }

 private:
  std::string path_;
  std::string tcp_host_, tcp_port_;
  size_t next_address_{};
  unsigned baudrate_;
  std::array<uint8_t, 4096> input_{};
  Clock::time_point retry_{};
  int fd_{-1};
  int error_{};
  unsigned generation_{};
  bool tcp_{};
  bool connecting_{};
};

// Devices on this link use COBS with a trailing zero and a little-endian CCITT CRC.
class CobsFrames {
 public:
  void reset();
  std::vector<std::vector<uint8_t>> consume(Bytes data);
  unsigned errors() const { return errors_; }
  static std::vector<uint8_t> encode(Bytes payload);

 private:
  std::array<uint8_t, 1024> encoded_{};
  size_t used_{};
  bool discard_{};
  unsigned errors_{};
};

template <class Packet>
std::vector<uint8_t> encode_packet(const Packet& packet) {
  return CobsFrames::encode({reinterpret_cast<const uint8_t*>(&packet), sizeof(Packet) - 2});
}
}  // namespace openmower::v1
