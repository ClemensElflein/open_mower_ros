#include "hardware.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

#include "vesc_driver/vesc_packet_factory.h"
#include "xesc_2040_driver/xesc_2040_datatypes.h"
#include "xesc_yfr4_driver/xesc_yfr4_datatypes.h"

namespace openmower::v1 {
namespace {
static_assert(std::endian::native == std::endian::little, "legacy packets use little-endian fields");

/// Require a nonzero timestamp at or before now and strictly younger than the timeout.
bool fresh(Clock::time_point timestamp, Clock::time_point now, Clock::duration timeout) {
  return timestamp != Clock::time_point{} && timestamp <= now && now - timestamp < timeout;
}

/// Copy a complete fixed-size wire packet without relying on input alignment.
template <typename T>
std::optional<T> unpack(Bytes packet) {
  if (packet.size() != sizeof(T)) return std::nullopt;
  T result;
  std::memcpy(&result, packet.data(), sizeof(T));
  return result;
}
}  // namespace

Esc::Esc(const EscConfig& config) : config_(config), port_(config.port) {}

void Esc::read(Clock::time_point now, Clock::duration startup) {
  if (!port_.connect(now)) { sample_.time = {}; return; }
  if (generation_ != port_.generation()) {
    generation_ = port_.generation();
    ready_at_ = now + startup;
    next_request_ = ready_at_;
    next_settings_ = ready_at_;
    cobs_.reset();
    vesc_.clear();
    sample_ = {};
    sample_.link_epoch = ++sample_epoch_;
    last_sequence_.reset();
    mini_version_known_ = false;
  }
  const auto data = port_.read();
  if (!port_.open()) { sample_.time = {}; return; }
  if (now < ready_at_) return;
  if (config_.kind == EscKind::mini) {
    read_vesc(now, data);
    if (now >= next_request_) {
      if (mini_version_known_) {
        port_.write(vesc_driver::VescPacketRequestValues{}.getFrame());
        next_request_ = now + 20ms;
      } else {
        port_.write(vesc_driver::VescPacketRequestFWVersion{}.getFrame());
        next_request_ = now + 500ms;
      }
    }
  } else {
    read_cobs(now, data);
    if (now >= next_settings_ && (sample_.time == Clock::time_point{} || (sample_.fault & FAULT_UNINITIALIZED))) {
      send_settings();
      next_settings_ = now + 500ms;
    }
  }
  if (!port_.open()) sample_.time = {};
}

void Esc::write(Clock::time_point now, double duty) {
  if (!port_.open() || now < ready_at_) return;
  duty = std::clamp(duty, -config_.max_duty, config_.max_duty) * (config_.reverse ? -1 : 1);
  switch (config_.kind) {
    case EscKind::mini:
      port_.write(vesc_driver::VescPacketSetDuty(duty).getFrame());
      break;
    case EscKind::xesc2040:
      port_.write(encode_packet(Xesc2040ControlPacket{XESC2040_MSG_TYPE_CONTROL, duty, 0}));
      break;
    case EscKind::yfr4:
      port_.write(encode_packet(XescYFR4ControlPacket{XESCYFR4_MSG_TYPE_CONTROL, duty, 0}));
      break;
  }
}

void Esc::send_settings() {
  if (config_.kind == EscKind::xesc2040) {
    Xesc2040SettingsPacket packet{.message_type = XESC2040_MSG_TYPE_SETTINGS, .hall_table = {},
        .motor_current_limit = config_.motor_current_limit, .acceleration = config_.acceleration,
        .has_motor_temp = config_.has_motor_temp, .min_motor_temp = config_.min_motor_temp,
        .max_motor_temp = config_.max_motor_temp, .min_pcb_temp = config_.min_pcb_temp,
        .max_pcb_temp = config_.max_pcb_temp, .crc = 0};
    std::copy(config_.hall_table.begin(), config_.hall_table.end(), packet.hall_table);
    port_.write(encode_packet(packet));
  } else if (config_.kind == EscKind::yfr4) {
    port_.write(encode_packet(XescYFR4SettingsPacket{XESCYFR4_MSG_TYPE_SETTINGS,
        config_.motor_current_limit, config_.min_pcb_temp, config_.max_pcb_temp, 0}));
  }
}

bool Esc::accept_sequence(uint32_t sequence, Clock::time_point now) {
  if (last_sequence_) {
    const auto delta = sequence - *last_sequence_;
    if (delta == 0) return false;
    if (delta > INT32_MAX) {
      if (fresh(sample_.time, now, 300ms)) return false;
      ++sample_epoch_;
    }
  }
  last_sequence_ = sequence;
  return true;
}

void Esc::read_cobs(Clock::time_point now, Bytes bytes) {
  for (const auto& frame : cobs_.consume(bytes)) {
    if (frame[0] != 1) continue;
    if (config_.kind == EscKind::xesc2040) {
      const auto p = unpack<Xesc2040StatusPacket>(frame);
      if (!p || frame[offsetof(Xesc2040StatusPacket, direction)] > 1 ||
          !std::isfinite(p->duty_cycle) || std::abs(p->duty_cycle) > 1 || !accept_sequence(p->seq, now)) continue;
      sample_ = {.time = now, .link_epoch = sample_epoch_, .tacho = p->tacho_absolute, .fault = static_cast<uint32_t>(p->fault_code),
          .firmware_major = p->fw_version_major, .firmware_minor = p->fw_version_minor, .reverse = p->direction,
          .duty = p->duty_cycle, .temperature = p->temperature_pcb,
          .motor_temperature = config_.has_motor_temp ? p->temperature_motor : NAN, .current = p->current_input};
    } else {
      const auto p = unpack<XescYFR4StatusPacket>(frame);
      if (!p || frame[offsetof(XescYFR4StatusPacket, direction)] > 1 ||
          !std::isfinite(p->duty_cycle) || std::abs(p->duty_cycle) > 1 || !accept_sequence(p->seq, now)) continue;
      sample_ = {.time = now, .link_epoch = sample_epoch_, .tacho = p->tacho_absolute, .fault = static_cast<uint32_t>(p->fault_code),
          .firmware_major = p->fw_version_major, .firmware_minor = p->fw_version_minor, .reverse = p->direction,
          .duty = p->duty_cycle, .temperature = p->temperature_pcb, .current = p->current_input,
          .rpm = static_cast<double>(p->rpm) * (p->direction ? -1 : 1)};
    }
  }
}

void Esc::read_vesc(Clock::time_point now, Bytes bytes) {
  vesc_.insert(vesc_.end(), bytes.begin(), bytes.end());
  size_t offset = 0;
  while (offset + 2 <= vesc_.size()) {
    const auto prefix = vesc_[offset];
    if (prefix != 2 && prefix != 3) { ++offset; continue; }
    const size_t header_size = prefix;
    if (offset + header_size > vesc_.size()) break;
    size_t body = vesc_[offset + 1];
    if (prefix == 3) body = (body << 8) | vesc_[offset + 2];
    const size_t size = header_size + body + 3;
    if (body == 0 || body > 1024) { ++offset; continue; }
    if (offset + size > vesc_.size()) break;
    const uint8_t command = vesc_[offset + header_size];
    // The existing packet decoders assume complete telemetry and use the short-frame header.
    if (prefix != 2 || (command == COMM_FW_VERSION && body < 3) ||
        (command == COMM_GET_VALUES && body <= FAULT_CODE)) { ++offset; ++vesc_errors_; continue; }
    const auto first = vesc_.cbegin() + static_cast<std::ptrdiff_t>(offset);
    int needed = 0;
    std::string error;
    const auto packet = vesc_driver::VescPacketFactory::createPacket(first, first + size, &needed, &error);
    if (!packet) { ++offset; ++vesc_errors_; continue; }
    offset += size;
    if (const auto version = std::dynamic_pointer_cast<vesc_driver::VescPacketFWVersion>(packet)) {
      sample_.firmware_major = version->fwMajor();
      sample_.firmware_minor = version->fwMinor();
      mini_version_known_ = true;
    } else if (const auto values = std::dynamic_pointer_cast<vesc_driver::VescPacketValues>(packet);
               values && mini_version_known_) {
      sample_.time = now;
      sample_.tacho = values->getDisplacement();
      sample_.fault = values->getFaultCode();
      sample_.reverse = values->getVelocityERPM() < 0;
      sample_.duty = values->getDuty();
      sample_.temperature = values->getMosTemp();
      sample_.motor_temperature = config_.has_motor_temp ? values->getMotorTemp() : NAN;
      sample_.current = values->getInputCurrent();
      sample_.rpm = config_.motor_pole_pairs ? values->getVelocityERPM() / config_.motor_pole_pairs : NAN;
    }
  }
  vesc_.erase(vesc_.begin(), vesc_.begin() + static_cast<std::ptrdiff_t>(offset));
}

Hardware::Hardware(Config config)
    : config_(std::move(config)), board_(config_.board_port), left_(config_.left), right_(config_.right),
      blade_(config_.blade) {}

void Hardware::invalidate_locked() {
  last_drive_ = last_blade_ = {};
  left_duty_ = right_duty_ = blade_duty_ = 0;
}

void Hardware::invalidate() {
  const std::scoped_lock lock(mutex_);
  last_heartbeat_ = {};
  ready_since_ = {};
  state_.drive_ready = state_.blade_ready = false;
  request_release_ = false;
  invalidate_locked();
}

void Hardware::heartbeat(uint16_t add, bool clear) {
  const std::scoped_lock lock(mutex_);
  last_heartbeat_ = Clock::now();
  state_.emergency_add = add;
  if (add != 0) invalidate_locked();
  if (clear && add == 0 && state_.board_ready && (state_.board.emergency_bitmask & ~LL_EMERGENCY_BIT_LATCH) == 0) {
    request_release_ = true;
    invalidate_locked();
  }
}

bool Hardware::accepts_command(Clock::time_point issued) const {
  const std::scoped_lock lock(mutex_);
  return state_.drive_ready && ready_since_ != Clock::time_point{} && issued >= ready_since_;
}

void Hardware::drive(double linear, double angular) {
  const std::scoped_lock lock(mutex_);
  const auto now = Clock::now();
  if (!state_.drive_ready || !fresh(last_heartbeat_, now, config_.heartbeat_timeout) ||
      !std::isfinite(linear) || !std::isfinite(angular)) {
    invalidate_locked();
    return;
  }
  last_drive_ = now;
  left_duty_ = std::clamp(linear - 0.5 * config_.wheel_distance_m * angular, -1.0, 1.0);
  right_duty_ = std::clamp(linear + 0.5 * config_.wheel_distance_m * angular, -1.0, 1.0);
}

void Hardware::blade(double speed) {
  const std::scoped_lock lock(mutex_);
  const auto now = Clock::now();
  if (!state_.blade_ready || !std::isfinite(speed) || !fresh(last_heartbeat_, now, config_.heartbeat_timeout)) {
    last_blade_ = {};
    blade_duty_ = 0;
    return;
  }
  last_blade_ = now;
  blade_duty_ = std::clamp(speed, -config_.blade_duty, config_.blade_duty);
}

void Hardware::panel(uint8_t mode, std::optional<float> quality) {
  const std::scoped_lock lock(mutex_);
  mode_ = mode;
  if (quality && std::isfinite(*quality)) gps_quality_ = static_cast<uint8_t>(std::clamp(*quality, 0.F, 1.F) * 100.F);
  panel_pending_ = true;
}

void Hardware::read_board(Clock::time_point now) {
  if (!board_.connect(now)) { state_.board_time = {}; return; }
  if (board_generation_ != board_.generation()) {
    board_generation_ = board_.generation();
    boot_until_ = now + config_.board_startup;
    next_config_ = boot_until_;
    config_tries_ = 5;
    state_.board_time = state_.imu_time = {};
    panel_events_.clear();
    last_panel_event_.reset();
    state_.config_seen = state_.config_mismatch = false;
    state_.config_length = 0;
    request_release_ = false;
    board_frames_.reset();
  }
  const auto data = board_.read();
  if (now < boot_until_) return;
  for (const auto& frame : board_frames_.consume(data)) read_board_packet(now, frame);
  if (!board_.open()) state_.board_time = {};
}

void Hardware::read_board_packet(Clock::time_point now, Bytes frame) {
  switch (frame[0]) {
    case PACKET_ID_LL_STATUS:
      if (const auto sample = unpack<ll_status>(frame)) {
        if (!fresh(state_.board_time, now, config_.board_timeout)) {
          config_tries_ = 5;
          next_config_ = now;
        }
        state_.board = *sample;
        state_.board_time = now;
        if ((sample->emergency_bitmask & ~LL_EMERGENCY_BIT_LATCH) != 0 || sample->emergency_bitmask == 0) {
          request_release_ = false;
        }
      }
      break;
    case PACKET_ID_LL_IMU:
      if (const auto sample = unpack<ll_imu>(frame)) { state_.imu = *sample; state_.imu_time = now; }
      break;
    case PACKET_ID_LL_UI_EVENT:
      if (const auto event = unpack<ll_ui_event>(frame)) {
        const bool duplicate = last_panel_event_ && event->button_id == last_panel_event_->wire.button_id &&
            event->press_duration == last_panel_event_->wire.press_duration && fresh(last_panel_event_->received, now, 300ms);
        if (!duplicate && panel_events_.size() < 16) {
          last_panel_event_ = PanelEvent{*event, now};
          panel_events_.push_back(*last_panel_event_);
        }
      }
      break;
    case PACKET_ID_LL_HIGH_LEVEL_CONFIG_REQ:
    case PACKET_ID_LL_HIGH_LEVEL_CONFIG_RSP: {
      const auto size = std::min(sizeof(config_.board_settings), frame.size() - 3);
      state_.config_seen = size != 0;
      state_.config_length = static_cast<unsigned>(size);
      state_.config_mismatch = std::memcmp(&config_.board_settings, frame.data() + 1, size) != 0;
      if (frame[0] == PACKET_ID_LL_HIGH_LEVEL_CONFIG_RSP) config_tries_ = 0;
      else {
        std::vector<uint8_t> response{PACKET_ID_LL_HIGH_LEVEL_CONFIG_RSP};
        const auto* begin = reinterpret_cast<const uint8_t*>(&config_.board_settings);
        response.insert(response.end(), begin, begin + size);
        board_.write(CobsFrames::encode(response));
      }
      break;
    }
  }
}

void Hardware::send_board(Clock::time_point now) {
  if (!board_.open() || now < boot_until_) return;
  const bool release = request_release_ && state_.board_ready && state_.heartbeat_fresh && state_.emergency_add == 0;
  if (!state_.board_ready || !state_.heartbeat_fresh) request_release_ = false;
  const ll_heartbeat heartbeat{PACKET_ID_LL_HEARTBEAT, static_cast<uint8_t>(state_.emergency_add != 0),
      static_cast<uint8_t>(release), 0};
  if (!board_.write(encode_packet(heartbeat))) { state_.board_ready = false; return; }
  if (config_tries_ && now >= next_config_) {
    std::vector<uint8_t> request{PACKET_ID_LL_HIGH_LEVEL_CONFIG_REQ};
    const auto* begin = reinterpret_cast<const uint8_t*>(&config_.board_settings);
    request.insert(request.end(), begin, begin + sizeof(config_.board_settings));
    board_.write(CobsFrames::encode(request));
    --config_tries_;
    next_config_ = now + 500ms;
  }
  if (panel_pending_ && now >= next_panel_) {
    const ll_high_level_state panel{PACKET_ID_LL_HIGH_LEVEL_STATE, mode_, gps_quality_, 0};
    panel_pending_ = !board_.write(encode_packet(panel));
    next_panel_ = now + 100ms;
  }
  if (!board_.open()) state_.board_ready = false;
}

void Hardware::update_motion() {
  const std::array samples{state_.left, state_.right};
  if (samples[0].time == previous_ticks_[0].time || samples[1].time == previous_ticks_[1].time) return;
  const auto previous = previous_ticks_;
  previous_ticks_ = samples;
  if (previous[0].time == Clock::time_point{} || previous[1].time == Clock::time_point{}) return;
  const std::array polarity{config_.left.reverse, config_.right.reverse};
  std::array<double, 2> speed{};
  for (size_t i = 0; i < samples.size(); ++i) {
    const auto delta = samples[i].tacho - previous[i].tacho;
    const auto dt = std::chrono::duration<double>(samples[i].time - previous[i].time).count();
    if (delta > INT32_MAX || dt <= 0) return;
    const double sign = samples[i].reverse != polarity[i] ? -1 : 1;
    speed[i] = sign * delta / (config_.wheel_ticks_per_m * dt);
    state_.ticks[i] = samples[i].tacho;
  }
  state_.twist[0] = (speed[0] + speed[1]) / 2;
  state_.twist[5] = (speed[1] - speed[0]) / config_.wheel_distance_m;
  state_.motion_time = std::max(samples[0].time, samples[1].time);
}

void Hardware::tick(Clock::time_point now) {
  const std::scoped_lock lock(mutex_);
  read_board(now);
  left_.read(now, config_.esc_startup);
  right_.read(now, config_.esc_startup);
  blade_.read(now, config_.esc_startup);
  const bool drive_link_changed = state_.left.link_epoch != left_.sample().link_epoch ||
      state_.right.link_epoch != right_.sample().link_epoch;
  const bool blade_link_changed = state_.blade.link_epoch != blade_.sample().link_epoch;
  state_.left = left_.sample();
  state_.right = right_.sample();
  state_.blade = blade_.sample();
  if (drive_link_changed || blade_link_changed) invalidate_locked();
  if (drive_link_changed) previous_ticks_ = {};
  state_.board_io_error = board_.error();
  state_.left_io_error = left_.error();
  state_.right_io_error = right_.error();
  state_.blade_io_error = blade_.error();
  state_.board_errors = board_frames_.errors();
  state_.esc_errors = left_.errors() + right_.errors() + blade_.errors();
  state_.board_ready = fresh(state_.board_time, now, config_.board_timeout) &&
      (state_.board.status_bitmask & LL_STATUS_BIT_INITIALIZED);
  state_.heartbeat_fresh = fresh(last_heartbeat_, now, config_.heartbeat_timeout);
  send_board(now);
  const auto healthy = [&](const EscSample& sample) {
    // The ESC watchdog bit is expected at startup, before the first zero command arrives.
    return fresh(sample.time, now, config_.esc_timeout) && sample.fault == 0;
  };
  const bool wheels_healthy = healthy(state_.left) && healthy(state_.right);
  const bool permitted = state_.board_ready && state_.board.emergency_bitmask == 0 &&
      state_.emergency_add == 0 && state_.heartbeat_fresh;
  const bool was_ready = state_.drive_ready;
  state_.drive_ready = permitted && wheels_healthy;
  if (state_.drive_ready && (!was_ready || drive_link_changed || blade_link_changed)) ready_since_ = now;
  if (!state_.drive_ready) ready_since_ = {};
  state_.blade_ready = config_.enable_blade && state_.drive_ready && healthy(state_.blade) && std::isfinite(state_.blade.rpm);
  if (!state_.drive_ready || !fresh(last_drive_, now, config_.drive_timeout)) invalidate_locked();
  if (!state_.blade_ready || !fresh(last_blade_, now, config_.blade_timeout)) {
    last_blade_ = {};
    blade_duty_ = 0;
  }
  left_.write(now, config_.commissioned ? left_duty_ : 0);
  if (!left_.connected()) invalidate_locked();
  right_.write(now, config_.commissioned ? right_duty_ : 0);
  if (!right_.connected()) invalidate_locked();
  blade_.write(now, config_.commissioned ? blade_duty_ : 0);
  if ((!left_.connected() || !right_.connected()) && state_.drive_ready) {
    state_.drive_ready = state_.blade_ready = false;
    left_.write(now, 0);
    right_.write(now, 0);
    blade_.write(now, 0);
  }
  if (wheels_healthy) update_motion();
  else previous_ticks_ = {};
}

void Hardware::stop() {
  const std::scoped_lock lock(mutex_);
  invalidate_locked();
  const auto now = Clock::now();
  left_.write(now, 0);
  right_.write(now, 0);
  blade_.write(now, 0);
}

std::deque<PanelEvent> Hardware::take_panel_events() {
  const std::scoped_lock lock(mutex_);
  std::deque<PanelEvent> events;
  events.swap(panel_events_);
  return events;
}

Snapshot Hardware::snapshot() const {
  const std::scoped_lock lock(mutex_);
  return state_;
}
}  // namespace openmower::v1
