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
  std::optional<Fix> consume(Bytes bytes, Clock::time_point now = Clock::now());
  void reset();
  const std::string& gga() const { return gga_; }

 private:
  std::optional<Fix> ubx(Bytes frame);
  std::optional<Fix> nmea(const std::string& line, Clock::time_point now);
  std::vector<uint8_t> buffer_;
  std::string gga_;
  struct Accuracy {
    uint32_t millis{};
    double horizontal{}, vertical{};
    Clock::time_point received{};
  };
  std::optional<Accuracy> gst_;
  std::optional<Fix> gga_fix_;
  std::optional<uint32_t> last_pvt_epoch_, last_gga_epoch_, last_gst_epoch_;
  uint32_t gga_millis_{};
  Clock::time_point gga_received_{};
  bool ubx_seen_{};
};
std::array<uint8_t, 24> ubx_wheel_ticks(uint32_t millis, uint32_t left, bool left_reverse,
                                       uint32_t right, bool right_reverse);
}  // namespace openmower::v1
