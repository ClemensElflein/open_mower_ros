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
  Clock::time_point captured{};
  std::string kind;
  bool velocity_valid{};
};

// Parses interleaved UBX-NAV-PVT and GGA from a stock receiver. NAV-PVT owns
// position once seen. The same byte stream may still carry GGA for diagnostics.
class GpsFrames {
 public:
  /// Buffer partial input and return at most one fix. Empty reads can release a GGA awaiting GST.
  std::optional<Fix> consume(Bytes bytes, Clock::time_point now = Clock::now());
  /// Discard pending data and clock references on receiver reconnect.
  void reset();
  /// Return the most recently accepted GGA sentence, including its checksum.
  const std::string& gga() const { return gga_; }

 private:
  struct ReceiverClock {
    /// Test whether an epoch advances the wrapping clock without changing its reference.
    bool newer(uint32_t value, uint32_t period) const;
    /// Estimate steady capture time and reject delayed, repeated or implausibly early epochs.
    std::optional<Clock::time_point> project(uint32_t value, uint32_t period, Clock::time_point now);
    struct EarlyPhase {
      uint32_t epoch;
      Clock::time_point received;
      Clock::duration advance;
    };
    std::optional<uint32_t> epoch;
    Clock::time_point projected{};
    std::optional<Clock::time_point> ordinary;
    std::optional<EarlyPhase> early;
    bool phase_established{};
  };
  /// Decode a checksum-verified NAV-PVT frame into position, ENU motion and fix quality.
  std::optional<Fix> ubx(Bytes frame) const;
  /// Validate one sentence and match GGA positions to GST uncertainty by UTC and arrival time.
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
  ReceiverClock pvt_clock_, gga_clock_;
  std::optional<uint32_t> last_gst_epoch_;
  uint32_t gga_millis_{};
  Clock::time_point gga_received_{};
  bool ubx_seen_{};
  bool initial_ubx_nofix_reported_{};
};
/// Encode a UBX ESF-MEAS packet with a millisecond time tag and two directional wheel counters.
std::array<uint8_t, 24> ubx_wheel_ticks(uint32_t millis, uint32_t left, bool left_reverse,
                                       uint32_t right, bool right_reverse);
}  // namespace openmower::v1
