#include "gps.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <numbers>
#include <sstream>
#include <string_view>

namespace openmower::v1 {
namespace {
uint32_t le32(Bytes bytes, size_t offset) {
  return bytes[offset] | (uint32_t(bytes[offset + 1]) << 8) | (uint32_t(bytes[offset + 2]) << 16) |
      (uint32_t(bytes[offset + 3]) << 24);
}

int32_t signed_le32(Bytes bytes, size_t offset) { return std::bit_cast<int32_t>(le32(bytes, offset)); }

std::optional<double> number(const std::string& value) {
  char* end = nullptr;
  const auto number = std::strtod(value.c_str(), &end);
  if (value.empty() || end != value.data() + value.size() || !std::isfinite(number)) return std::nullopt;
  return number;
}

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

void GpsFrames::reset() { buffer_.clear(); gga_.clear(); ubx_seen_ = false; }

std::optional<Fix> GpsFrames::consume(Bytes bytes) {
  buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
  size_t offset = 0;
  std::optional<Fix> result;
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
      if (auto fix = ubx(frame)) result = std::move(fix);
      offset += count;
    } else if (buffer_[offset] == '$') {
      const auto begin = buffer_.begin() + static_cast<std::ptrdiff_t>(offset);
      const auto end = std::find_if(begin + 1, buffer_.end(), [](auto c) { return c == '\n' || c == '$' || c == 0xb5; });
      if (end == buffer_.end() && buffer_.size() - offset < 128) break;
      if (end != buffer_.end() && *end == '\n' && end - begin < 128) {
        if (auto fix = nmea(std::string(begin, end)); fix && !ubx_seen_) result = std::move(fix);
        offset += static_cast<size_t>(end - begin) + 1;
      } else {
        ++offset;
      }
    } else {
      ++offset;
    }
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(offset));
  return result;
}

std::optional<Fix> GpsFrames::ubx(Bytes frame) {
  if (frame[2] != 1 || frame[3] != 7 || frame.size() != 100) return std::nullopt;
  ubx_seen_ = true;
  const auto pvt = frame.subspan(6, 92);
  Fix fix;
  fix.receiver_millis = le32(pvt, 0);
  const bool valid = (pvt[21] & 1) != 0 && pvt[20] >= 2 && pvt[20] <= 4;
  if (!valid) {
    fix.kind = "NOFIX";
    fix.position.fill(NAN);
    return fix;
  }
  const auto rtk = (pvt[21] >> 6) & 3;
  fix.kind = rtk == 2 ? "FIX" : rtk == 1 ? "FLOAT" : "SINGLE";
  fix.position = {signed_le32(pvt, 28) * 1e-7, signed_le32(pvt, 24) * 1e-7, signed_le32(pvt, 32) / 1000.0};
  fix.horizontal_accuracy = le32(pvt, 40) / 1000.0;
  fix.vertical_accuracy = le32(pvt, 44) / 1000.0;
  fix.motion = {signed_le32(pvt, 52) / 1000.0, signed_le32(pvt, 48) / 1000.0, -signed_le32(pvt, 56) / 1000.0};
  const double to_rad = std::numbers::pi / 180.0;
  fix.heading = {std::remainder(std::numbers::pi / 2 - signed_le32(pvt, 64) * 1e-5 * to_rad, 2 * std::numbers::pi),
      le32(pvt, 72) * 1e-5 * to_rad};
  fix.velocity_valid = true;
  return fix;
}

std::optional<Fix> GpsFrames::nmea(const std::string& line) {
  const auto star = line.find('*');
  if (star == std::string::npos || (line.size() != star + 3 &&
      !(line.size() == star + 4 && line.back() == '\r'))) return std::nullopt;
  const auto payload = line.substr(1, star - 1);
  if (payload.size() < 6 || payload.substr(2, 4) != "GGA,") return std::nullopt;
  uint8_t checksum{};
  for (const char c : payload) checksum ^= c;
  const auto hex = line.substr(star + 1, 2);
  char* end = nullptr;
  const auto expected = std::strtoul(hex.c_str(), &end, 16);
  if (end != hex.data() + hex.size() || checksum != expected) return std::nullopt;
  std::istringstream input(payload);
  std::vector<std::string> fields;
  for (std::string value; std::getline(input, value, ',');) fields.push_back(std::move(value));
  if (fields.size() < 12) return std::nullopt;
  gga_ = line;
  Fix fix;
  const auto lat = coordinate(fields[2], fields[3], true);
  const auto lon = coordinate(fields[4], fields[5], false);
  const auto height = number(fields[9]);
  const auto geoid = number(fields[11]);
  const auto quality = number(fields[6]);
  if (!quality || *quality == 0 || !lat || !lon || !height || !geoid) {
    fix.kind = "NOFIX";
    fix.position.fill(NAN);
    return fix;
  }
  fix.kind = *quality == 4 ? "FIX" : *quality == 5 ? "FLOAT" : "SINGLE";
  fix.position = {*lat, *lon, *height + *geoid};
  return fix;
}
}  // namespace openmower::v1
