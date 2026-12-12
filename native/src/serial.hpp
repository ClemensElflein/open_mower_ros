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
  /// Validate a serial path's baud rate or an explicitly enabled GPS TCP endpoint.
  SerialPort(std::string path, unsigned baudrate = 115200, bool allow_tcp = false);
  /// Close the owned descriptor, including a pending connection.
  ~SerialPort();
  /// Keep descriptor ownership exclusive to one port.
  SerialPort(const SerialPort&) = delete;
  /// Prevent assignment from sharing a live descriptor.
  SerialPort& operator=(const SerialPort&) = delete;
  /// Advance connection attempts with retry backoff and report whether I/O is ready.
  bool connect(Clock::time_point now);
  /// Close any active or pending connection.
  void disconnect();
  /// Borrow bytes until the next read. An empty span can mean no input or a disconnected port.
  Bytes read();
  /// Send a complete frame in one write and disconnect on a short write or error.
  bool write(Bytes data);
  /// Report whether the descriptor is ready for data transfer.
  bool open() const { return fd_ >= 0 && !connecting_; }
  /// Check whether an endpoint was supplied for this optional port.
  bool configured() const { return !path_.empty(); }
  /// Count successful opens so decoders can discard data spanning a reconnect.
  unsigned generation() const { return generation_; }
  /// Return the recorded connection or I/O error code.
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
  /// Drop a partial frame without clearing the cumulative error count.
  void reset();
  /// Buffer fragments and return decoded frames that pass CRC, including the CRC bytes.
  std::vector<std::vector<uint8_t>> consume(Bytes data);
  /// Count oversized or invalid frames encountered at delimiters.
  unsigned errors() const { return errors_; }
  /// Append a little-endian CRC and return a zero-terminated COBS frame.
  static std::vector<uint8_t> encode(Bytes payload);

 private:
  std::array<uint8_t, 1024> encoded_{};
  size_t used_{};
  bool discard_{};
  unsigned errors_{};
};

/// Encode a packed packet, replacing its final two-byte CRC field with the computed checksum.
template <class Packet>
std::vector<uint8_t> encode_packet(const Packet& packet) {
  return CobsFrames::encode({reinterpret_cast<const uint8_t*>(&packet), sizeof(Packet) - 2});
}
}  // namespace openmower::v1
