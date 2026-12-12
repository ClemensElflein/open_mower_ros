#include "gps.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <numbers>
#include <sstream>
#include <string_view>
#include <utility>

namespace openmower::v1 {
namespace {
/// Rollover period of NMEA time of day, in milliseconds.
constexpr uint32_t day_millis = 86'400'000;
/// Rollover period of UBX GPS time of week, in milliseconds.
constexpr uint32_t week_millis = 7 * day_millis;
/// Maximum wait for a matching GGA position and GST accuracy report.
constexpr auto pairing_limit = std::chrono::milliseconds(400);

/// Return forward elapsed time across rollover, rejecting repeats and ambiguous half-period jumps.
std::optional<uint32_t> epoch_delta(uint32_t value, uint32_t previous, uint32_t period) {
  const auto delta = (value + period - previous) % period;
  if (delta == 0 || delta >= period / 2) return std::nullopt;
  return delta;
}

/// Record the first or next advancing receiver epoch within its period.
bool new_epoch(uint32_t value, uint32_t period, std::optional<uint32_t>& previous) {
  if (value >= period || (previous && !epoch_delta(value, *previous, period))) return false;
  previous = value;
  return true;
}

/// Read a little-endian word at a validated UBX payload offset.
uint32_t le32(Bytes bytes, size_t offset) {
  return bytes[offset] | (uint32_t(bytes[offset + 1]) << 8) | (uint32_t(bytes[offset + 2]) << 16) |
      (uint32_t(bytes[offset + 3]) << 24);
}

/// Interpret the four payload bytes at the given offset as a signed little-endian value.
int32_t signed_le32(Bytes bytes, size_t offset) { return std::bit_cast<int32_t>(le32(bytes, offset)); }

/// Parse a complete finite numeric NMEA field.
std::optional<double> number(const std::string& value) {
  char* end = nullptr;
  const auto number = std::strtod(value.c_str(), &end);
  if (value.empty() || end != value.data() + value.size() || !std::isfinite(number)) return std::nullopt;
  return number;
}

/// Convert an NMEA UTC field to milliseconds since midnight.
std::optional<uint32_t> utc_millis(const std::string& value) {
  const auto raw = number(value);
  if (!raw || *raw < 0 || *raw >= 240000) return std::nullopt;
  const auto hhmm = static_cast<uint32_t>(*raw / 100);
  const auto hours = hhmm / 100;
  const auto minutes = hhmm % 100;
  const auto seconds = *raw - hhmm * 100;
  if (minutes >= 60 || seconds >= 60) return std::nullopt;
  const auto millis = (hours * 3600 + minutes * 60) * 1000 + static_cast<uint32_t>(std::lround(seconds * 1000));
  return millis < day_millis ? std::optional<uint32_t>(millis) : std::nullopt;
}

/// Convert degrees, minutes and hemisphere to signed decimal degrees within geographic bounds.
std::optional<double> coordinate(const std::string& field, const std::string& direction, bool latitude) {
  const auto raw = number(field);
  const auto positive = latitude ? "N" : "E";
  const auto negative = latitude ? "S" : "W";
  if (!raw || *raw < 0 || (direction != positive && direction != negative)) return std::nullopt;
  const auto degrees = std::floor(*raw / 100);
  const auto minutes = *raw - degrees * 100;
  const auto decimal = degrees + minutes / 60;
  if (minutes >= 60 || decimal > (latitude ? 90 : 180)) return std::nullopt;
  return direction == positive ? decimal : -decimal;
}
}  // namespace

bool GpsFrames::ReceiverClock::newer(uint32_t value, uint32_t period) const {
  return value < period && (!epoch || epoch_delta(value, *epoch, period).has_value());
}

std::optional<Clock::time_point> GpsFrames::ReceiverClock::project(uint32_t value, uint32_t period, Clock::time_point now) {
  using namespace std::chrono_literals;
  if (!newer(value, period)) return std::nullopt;
  if (!epoch) {
    epoch = value;
    projected = now;
    return now;
  }
  const auto step = std::chrono::duration_cast<Clock::duration>(std::chrono::milliseconds(*epoch_delta(value, *epoch, period)));
  auto capture = projected + step;
  // Allow 1000 ppm of oscillator drift and small serial jitter. Delayed
  // samples never advance the reference, so a backlog cannot re-anchor it.
  const auto drift = step / 1000;
  if (now - capture > 350ms) return std::nullopt;
  const auto advance = capture - now;
  if (advance > 35ms + drift) {
    // The first read may itself have waited in the serial queue. Before
    // the phase is established, two advancing epochs in separate reads
    // can corroborate an earlier phase. A future jump cannot change a
    // reference already confirmed by timely receiver updates.
    if (phase_established || advance > 350ms) return std::nullopt;
    if (!early || now - early->received > 1500ms || std::chrono::abs(advance - early->advance) > 20ms) {
      early = EarlyPhase{value, now, advance};
      return std::nullopt;
    }
    if (!epoch_delta(value, early->epoch, period) || now - early->received < 20ms) return std::nullopt;
    capture -= std::max(advance, early->advance);
    phase_established = true;
  } else if (!phase_established && std::chrono::abs(advance) <= 35ms) {
    if (!ordinary) ordinary = now;
    else if (now - *ordinary >= 20ms) phase_established = true;
  }
  early.reset();
  epoch = value;
  projected = std::min(now, capture + drift);
  return std::min(now, capture);
}

void GpsFrames::reset() {
  buffer_.clear();
  gga_.clear();
  gga_fix_.reset();
  gst_.reset();
  pvt_clock_ = {};
  gga_clock_ = {};
  last_gst_epoch_.reset();
  ubx_seen_ = false;
  initial_ubx_nofix_reported_ = false;
}

std::optional<Fix> GpsFrames::consume(Bytes bytes, Clock::time_point now) {
  buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
  size_t offset = 0;
  std::optional<Fix> result, latest_ubx;
  std::optional<ReceiverClock> early_pvt_clock;
  while (offset < buffer_.size()) {
    if (buffer_[offset] == 0xb5) {
      if (buffer_.size() - offset < 2) break;
      if (buffer_[offset + 1] != 0x62) { ++offset; continue; }
      if (buffer_.size() - offset < 6) break;
      const size_t body = buffer_[offset + 4] | (size_t(buffer_[offset + 5]) << 8);
      if (body > 512) { ++offset; continue; }
      const size_t count = body + 8;
      if (buffer_.size() - offset < count) break;
      const Bytes frame{buffer_.data() + offset, count};
      uint8_t a{}, b{};
      for (auto byte : frame.subspan(2, body + 4)) { a += byte; b += a; }
      if (a != frame[count - 2] || b != frame[count - 1]) { ++offset; continue; }
      if (auto fix = ubx(frame); fix && pvt_clock_.newer(fix->receiver_millis, week_millis)) {
        auto trial = pvt_clock_;
        const bool newer = !latest_ubx || epoch_delta(fix->receiver_millis, latest_ubx->receiver_millis, week_millis) ||
            (!pvt_clock_.epoch && latest_ubx->kind == "NOFIX" && fix->kind != "NOFIX");
        if (newer) {
          if (trial.project(fix->receiver_millis, week_millis, now)) latest_ubx = std::move(fix);
          else if (trial.early && trial.early->received == now) early_pvt_clock = trial;
        }
      }
      offset += count;
    } else if (buffer_[offset] == '$') {
      const auto begin = buffer_.begin() + static_cast<std::ptrdiff_t>(offset);
      const auto end = std::find_if(begin + 1, buffer_.end(), [](auto c) { return c == '\n' || c == '$' || c == 0xb5; });
      if (end == buffer_.end() && buffer_.size() - offset < 128) break;
      if (end != buffer_.end() && *end == '\n' && end - begin < 128) {
        if (auto fix = nmea(std::string(begin, end), now); fix && !ubx_seen_) result = std::move(fix);
        offset += static_cast<size_t>(end - begin) + 1;
      } else {
        ++offset;
      }
    } else {
      ++offset;
    }
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(offset));
  if (latest_ubx) {
    ubx_seen_ = true;
    gga_fix_.reset();
    // Cold receivers may send NOFIX with an uninitialized week clock. Report
    // that once without pinning a clock offset which would block the first fix.
    if (!pvt_clock_.epoch && latest_ubx->kind == "NOFIX") {
      if (initial_ubx_nofix_reported_) return std::nullopt;
      initial_ubx_nofix_reported_ = true;
      latest_ubx->captured = now;
      return latest_ubx;
    }
    const auto capture = pvt_clock_.project(latest_ubx->receiver_millis, week_millis, now);
    if (!capture) return std::nullopt;
    latest_ubx->captured = *capture;
    return latest_ubx;
  }
  if (early_pvt_clock) pvt_clock_ = *early_pvt_clock;
  if (!ubx_seen_ && gga_fix_ && now - gga_received_ >= pairing_limit) {
    result = std::exchange(gga_fix_, std::nullopt);
  }
  return result;
}

std::optional<Fix> GpsFrames::ubx(Bytes frame) const {
  if (frame[2] != 1 || frame[3] != 7 || frame.size() != 100) return std::nullopt;
  const auto pvt = frame.subspan(6, 92);
  const auto epoch = le32(pvt, 0);
  if (epoch >= week_millis) return std::nullopt;
  Fix fix;
  fix.receiver_millis = epoch;
  const auto lat = signed_le32(pvt, 28) * 1e-7;
  const auto lon = signed_le32(pvt, 24) * 1e-7;
  const bool valid = (pvt[21] & 1) && !(pvt[78] & 1) && pvt[20] >= 2 && pvt[20] <= 4 &&
      std::abs(lat) <= 90 && std::abs(lon) <= 180;
  if (!valid) {
    fix.kind = "NOFIX";
    fix.position.fill(NAN);
    return fix;
  }
  const auto rtk = (pvt[21] >> 6) & 3;
  fix.kind = rtk == 2 ? "FIX" : rtk == 1 ? "FLOAT" : "SINGLE";
  fix.position = {lat, lon, signed_le32(pvt, 32) / 1000.0};
  fix.horizontal_accuracy = le32(pvt, 40) / 1000.0;
  fix.vertical_accuracy = le32(pvt, 44) / 1000.0;
  fix.motion = {signed_le32(pvt, 52) / 1000.0, signed_le32(pvt, 48) / 1000.0, -signed_le32(pvt, 56) / 1000.0};
  const double to_rad = std::numbers::pi / 180.0;
  fix.heading = {std::remainder(std::numbers::pi / 2 - signed_le32(pvt, 64) * 1e-5 * to_rad, 2 * std::numbers::pi),
      le32(pvt, 72) * 1e-5 * to_rad};
  fix.velocity_valid = true;
  return fix;
}

std::optional<Fix> GpsFrames::nmea(const std::string& line, Clock::time_point now) {
  const auto star = line.find('*');
  if (star == std::string::npos || (line.size() != star + 3 &&
      !(line.size() == star + 4 && line.back() == '\r'))) return std::nullopt;
  const auto payload = line.substr(1, star - 1);
  if (payload.size() < 6 || (payload.substr(2, 4) != "GGA," && payload.substr(2, 4) != "GST,")) return std::nullopt;
  uint8_t checksum{};
  for (const char c : payload) checksum ^= c;
  const auto hex = line.substr(star + 1, 2);
  char* end = nullptr;
  const auto expected = std::strtoul(hex.c_str(), &end, 16);
  if (end != hex.data() + hex.size() || checksum != expected) return std::nullopt;
  std::istringstream input(payload);
  std::vector<std::string> fields;
  for (std::string value; std::getline(input, value, ',');) fields.push_back(std::move(value));
  if (fields.size() < 2) return std::nullopt;
  const auto millis = utc_millis(fields[1]);
  if (!millis) return std::nullopt;
  const auto same_epoch = [&](uint32_t value, Clock::time_point received) {
    return std::abs(static_cast<int32_t>(*millis) - static_cast<int32_t>(value)) < 50 &&
        now >= received && now - received <= pairing_limit;
  };
  if (payload.substr(2, 4) == "GST,") {
    if (fields.size() < 9) return std::nullopt;
    const auto lat_sigma = number(fields[6]);
    const auto lon_sigma = number(fields[7]);
    const auto alt_sigma = number(fields[8]);
    if (!lat_sigma || !lon_sigma || !alt_sigma || *lat_sigma <= 0 || *lon_sigma <= 0 || *alt_sigma <= 0 ||
        !new_epoch(*millis, day_millis, last_gst_epoch_)) return std::nullopt;
    gst_ = Accuracy{*millis, std::max(*lat_sigma, *lon_sigma), *alt_sigma, now};
    if (!gga_fix_ || !same_epoch(gga_millis_, gga_received_)) return std::nullopt;
    auto fix = std::exchange(gga_fix_, std::nullopt);
    fix->horizontal_accuracy = gst_->horizontal;
    fix->vertical_accuracy = gst_->vertical;
    return fix;
  }
  if (fields.size() < 12) return std::nullopt;
  const auto capture = gga_clock_.project(*millis, day_millis, now);
  if (!capture) return std::nullopt;
  gga_ = line;
  Fix fix;
  fix.receiver_millis = *millis;
  fix.captured = *capture;
  const auto lat = coordinate(fields[2], fields[3], true);
  const auto lon = coordinate(fields[4], fields[5], false);
  const auto height = number(fields[9]);
  const auto geoid = number(fields[11]);
  const auto quality = number(fields[6]);
  if (!quality || *quality == 0 || !lat || !lon || !height || !geoid) {
    fix.kind = "NOFIX";
    fix.position.fill(NAN);
    gga_fix_.reset();
    return fix;
  }
  fix.kind = *quality == 4 ? "FIX" : *quality == 5 ? "FLOAT" : "SINGLE";
  fix.position = {*lat, *lon, *height + *geoid};
  auto previous = std::exchange(gga_fix_, std::nullopt);
  if (gst_ && same_epoch(gst_->millis, gst_->received)) {
    fix.horizontal_accuracy = gst_->horizontal;
    fix.vertical_accuracy = gst_->vertical;
    return fix;
  }
  // Wait briefly for a matching GST. Publish each position epoch once, with
  // unknown covariance if its GST never comes. A new GGA flushes the old one.
  gga_millis_ = *millis;
  gga_received_ = now;
  gga_fix_ = fix;
  return previous;
}

std::array<uint8_t, 24> ubx_wheel_ticks(uint32_t millis, uint32_t left, bool left_reverse,
                                       uint32_t right, bool right_reverse) {
  std::array<uint8_t, 24> frame{0xb5, 0x62, 0x10, 0x02, 16, 0};
  const auto write_word = [&](size_t offset, uint32_t word) {
    for (unsigned i = 0; i < 4; ++i) frame[offset + i] = static_cast<uint8_t>(word >> (8 * i));
  };
  const auto measure = [](uint32_t ticks, bool reverse, uint32_t wheel) {
    return (ticks & 0x7fffff) | (static_cast<uint32_t>(reverse) << 23) | (wheel << 24);
  };
  write_word(6, millis);
  // Bytes 10 through 13 leave the flags and data provider ID at zero.
  write_word(14, measure(left, left_reverse, 8));
  write_word(18, measure(right, right_reverse, 9));
  for (size_t i = 2; i < frame.size() - 2; ++i) {
    frame[22] += frame[i];
    frame[23] += frame[22];
  }
  return frame;
}
}  // namespace openmower::v1
