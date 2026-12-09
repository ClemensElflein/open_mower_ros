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
  explicit Esc(const EscConfig& config);
  void read(Clock::time_point now, Clock::duration startup);
  void write(Clock::time_point now, double duty);
  bool connected() const { return port_.open(); }
  int error() const { return port_.error(); }
  unsigned errors() const { return cobs_.errors() + vesc_errors_; }
  const EscSample& sample() const { return sample_; }

 private:
  bool accept_sequence(uint32_t sequence, Clock::time_point now);
  void send_settings();
  void read_vesc(Clock::time_point now, Bytes bytes);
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
  explicit Hardware(Config config);
  void tick(Clock::time_point now);
  void stop();
  void invalidate();
  void heartbeat(uint16_t add, bool clear);
  bool accepts_command(Clock::time_point issued) const;
  void drive(double linear, double angular);
  void blade(double speed);
  void panel(uint8_t mode, std::optional<float> gps_quality);
  Snapshot snapshot() const;
  std::deque<PanelEvent> take_panel_events();
  const Config& config() const { return config_; }

 private:
  void invalidate_locked();
  void read_board(Clock::time_point now);
  void read_board_packet(Clock::time_point now, Bytes frame);
  void send_board(Clock::time_point now);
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
