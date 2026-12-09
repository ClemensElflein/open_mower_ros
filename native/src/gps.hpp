#pragma once

#include <limits>
#include <optional>
#include <string>

#include "serial.hpp"

namespace openmower::v1 {
struct Fix {
  std::array<double, 3> position{};
  std::array<double, 3> motion{};
  std::array<double, 2> heading{};
  double horizontal_accuracy{std::numeric_limits<double>::quiet_NaN()};
  double vertical_accuracy{std::numeric_limits<double>::quiet_NaN()};
  uint32_t receiver_millis{};
  std::string kind;
  bool velocity_valid{};
};

// Parses interleaved UBX-NAV-PVT and GGA from a stock receiver. NAV-PVT owns
// position once seen. The same byte stream may still carry GGA for diagnostics.
class GpsFrames {
 public:
  std::optional<Fix> consume(Bytes bytes);
  void reset();
  const std::string& gga() const { return gga_; }

 private:
  std::optional<Fix> ubx(Bytes frame);
  std::optional<Fix> nmea(const std::string& line);
  std::vector<uint8_t> buffer_;
  std::string gga_;
  bool ubx_seen_{};
};
}  // namespace openmower::v1
