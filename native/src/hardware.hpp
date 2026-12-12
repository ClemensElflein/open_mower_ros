#pragma once

#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <vector>

#include "config.hpp"
#include "serial.hpp"

namespace openmower::v1 {
struct EscSample {
  Clock::time_point time{};
  uint64_t link_epoch{};
  uint32_t tacho{};
  uint32_t fault{};
  unsigned firmware_major{};
  unsigned firmware_minor{};
  bool reverse{};
  double duty{};
  double temperature{std::numeric_limits<double>::quiet_NaN()};
  double motor_temperature{std::numeric_limits<double>::quiet_NaN()};
  double current{std::numeric_limits<double>::quiet_NaN()};
  double rpm{std::numeric_limits<double>::quiet_NaN()};
};

class Esc {
 public:
  /// Prepare a controller for the configured serial port and motor polarity.
  explicit Esc(const EscConfig& config);
  /// Reconnect as needed, honor startup delay and service telemetry or configuration requests.
  void read(Clock::time_point now, Clock::duration startup);
  /// Apply duty limits and polarity before sending a command to a ready port.
  void write(Clock::time_point now, double duty);
  /// Report whether the serial link is open independently of telemetry age.
  bool connected() const { return port_.open(); }
  /// Return the port's recorded I/O error code.
  int error() const { return port_.error(); }
  /// Count rejected COBS and VESC frames across reconnects.
  unsigned errors() const { return cobs_.errors() + vesc_errors_; }
  /// Borrow the latest controller reading. A zero timestamp marks missing feedback.
  const EscSample& sample() const { return sample_; }

 private:
  /// Track wrapping status sequence numbers and start a new epoch on a reset after silence.
  bool accept_sequence(uint32_t sequence, Clock::time_point now);
  /// Send the model-specific settings packet for a 2040 or YFR4 controller.
  void send_settings();
  /// Buffer partial VESC frames and accept telemetry only after identifying the firmware.
  void read_vesc(Clock::time_point now, Bytes bytes);
  /// Decode complete xESC status frames and validate sequence, direction and duty.
  void read_cobs(Clock::time_point now, Bytes bytes);
  EscConfig config_;
  SerialPort port_;
  CobsFrames cobs_;
  std::vector<uint8_t> vesc_;
  EscSample sample_;
  Clock::time_point ready_at_{}, next_request_{}, next_settings_{};
  unsigned generation_{}, vesc_errors_{};
  uint64_t sample_epoch_{};
  std::optional<uint32_t> last_sequence_;
  bool mini_version_known_{};
};

struct PanelEvent {
  ll_ui_event wire;
  Clock::time_point received;
};

struct Snapshot {
  ll_status board{};
  ll_imu imu{};
  Clock::time_point board_time{}, imu_time{}, motion_time{};
  EscSample left{}, right{}, blade{};
  bool board_ready{}, drive_ready{}, blade_ready{}, heartbeat_fresh{};
  bool config_seen{}, config_mismatch{};
  unsigned config_length{}, board_errors{}, esc_errors{};
  int board_io_error{}, left_io_error{}, right_io_error{}, blade_io_error{};
  uint16_t emergency_add{};
  std::array<double, 6> twist{};
  std::array<uint32_t, 2> ticks{};
};

class Hardware {
 public:
  /// Prepare the mainboard and controller links using the supplied configuration.
  explicit Hardware(Config config);
  /// Poll hardware, recompute readiness and send only targets that remain valid.
  void tick(Clock::time_point now);
  /// Forget all targets and attempt an immediate zero-duty write on every controller.
  void stop();
  /// Revoke heartbeat and command readiness, including any pending latch release.
  void invalidate();
  /// Record high-level emergency bits and request release only when no other cause is active.
  void heartbeat(uint16_t add, bool clear);
  /// Check whether a command was issued during the current drive-ready interval.
  bool accepts_command(Clock::time_point issued) const;
  /// Convert forward speed and yaw rate to wheel duties, clearing invalid targets.
  void drive(double linear, double angular);
  /// Limit signed blade demand and drop it when feedback or heartbeat is unavailable.
  void blade(double speed);
  /// Queue the panel mode and optionally convert fractional GPS quality to percent.
  void panel(uint8_t mode, std::optional<float> gps_quality);
  /// Copy a consistent view of measurements, link errors and readiness under the hardware lock.
  Snapshot snapshot() const;
  /// Transfer all queued button events to the caller in arrival order.
  std::deque<PanelEvent> take_panel_events();
  /// Borrow the fixed settings shared by the hardware loop and services.
  const Config& config() const { return config_; }

 private:
  /// Clear target timestamps and duties while holding the hardware mutex.
  void invalidate_locked();
  /// Reset per-connection board state and process frames after the startup delay.
  void read_board(Clock::time_point now);
  /// Dispatch a verified frame to telemetry, button deduplication or configuration exchange.
  void read_board_packet(Clock::time_point now, Bytes frame);
  /// Send the board heartbeat and any due configuration or display updates.
  void send_board(Clock::time_point now);
  /// Derive forward speed and yaw rate once both wheel counters have new samples.
  void update_motion();
  Config config_;
  SerialPort board_;
  Esc left_, right_, blade_;
  CobsFrames board_frames_;
  mutable std::mutex mutex_;
  Snapshot state_;
  std::deque<PanelEvent> panel_events_;
  std::optional<PanelEvent> last_panel_event_;
  Clock::time_point ready_since_{}, boot_until_{}, next_config_{}, last_heartbeat_{}, last_drive_{}, last_blade_{}, next_panel_{};
  std::array<EscSample, 2> previous_ticks_{};
  double left_duty_{}, right_duty_{}, blade_duty_{};
  unsigned board_generation_{}, config_tries_{};
  bool request_release_{}, panel_pending_{};
  uint8_t mode_{}, gps_quality_{};
};
}  // namespace openmower::v1
