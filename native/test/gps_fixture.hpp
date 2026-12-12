#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

/// Build a checksummed NAV-PVT frame at the given GPS week millisecond with selectable position validity.
inline std::array<uint8_t, 100> pvt(uint32_t epoch, bool valid_position = true) {
  std::array<uint8_t, 100> frame{0xb5, 0x62, 1, 7, 92, 0};
  const auto word = [&](size_t offset, uint32_t value) {
    for (unsigned byte = 0; byte < 4; ++byte) frame[6 + offset + byte] = static_cast<uint8_t>(value >> (byte * 8));
  };
  word(0, epoch);
  frame[6 + 20] = 3;
  frame[6 + 21] = 0x81;
  frame[6 + 78] = valid_position ? 0 : 1;
  word(24, 117733333);
  word(28, 481173000);
  word(40, 20);
  word(44, 30);
  for (size_t byte = 2; byte < 98; ++byte) { frame[98] += frame[byte]; frame[99] += frame[98]; }
  return frame;
}
