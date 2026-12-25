#pragma once

#include <stdint.h>

// Reads one VL53L5CX frame with bounds checks. Pure: also compiled by
// test/native-candidate. Layout as in ST's driver 1.3.9.

constexpr int kDepthZones = 64;
constexpr uint16_t kDepthTargetsBlock = 0xDB84;
constexpr uint16_t kDepthDistanceBlock = 0xDF44;
constexpr uint16_t kDepthStatusBlock = 0xE084;
constexpr int16_t kDepthMinMm = 20;    // sensor range, ST datasheet
constexpr int16_t kDepthMaxMm = 4000;

struct DepthFrame {
  // Millimetres per zone in the sensor's own order, 0 = nothing measured.
  int16_t mm[kDepthZones];
  uint8_t validZones;
  int16_t nearestMm;  // 0 when validZones is 0
};

// raw: the frame as it comes over I2C. Returns false, and leaves *out alone,
// if the frame is torn (header and footer disagree) or a block does not fit.
inline bool depthParseFrame(const uint8_t *raw, uint32_t size, DepthFrame *out) {
  if (size < 32 || size % 4 != 0) return false;
  if (raw[8] != raw[size - 4] || raw[9] != raw[size - 3]) return false;
  const auto word = [raw](uint32_t at) {
    return static_cast<uint32_t>(raw[at]) << 24 | static_cast<uint32_t>(raw[at + 1]) << 16 |
        static_cast<uint32_t>(raw[at + 2]) << 8 | raw[at + 3];
  };
  // Byte n of the driver's view after its 32-bit swap.
  const auto byteAt = [raw](uint32_t at) { return raw[(at & ~3u) + 3 - (at & 3u)]; };
  uint32_t targets = 0, distance = 0, status = 0;
  for (uint32_t at = 16; at + 4 <= size && !(targets && distance && status);) {
    const uint32_t header = word(at);
    const uint32_t type = header & 0xF, count = (header >> 4) & 0xFFF;
    const uint16_t index = static_cast<uint16_t>(header >> 16);
    const uint32_t length = type > 1 && type < 0xD ? type * count : count;
    const uint32_t need = index == kDepthDistanceBlock ? 2 * kDepthZones : kDepthZones;
    const bool wanted = index == kDepthTargetsBlock || index == kDepthDistanceBlock ||
        index == kDepthStatusBlock;
    if (wanted) {
      if (length != need || at + 4 + length > size) return false;
      if (index == kDepthTargetsBlock) targets = at + 4;
      else if (index == kDepthDistanceBlock) distance = at + 4;
      else status = at + 4;
    }
    at += 4 + ((length + 3) & ~3u);
  }
  if (!targets || !distance || !status) return false;
  DepthFrame frame = {};
  for (int zone = 0; zone < kDepthZones; ++zone) {
    const uint8_t quality = byteAt(status + zone);
    // 5 and 9: ST calls these ranges valid.
    if (byteAt(targets + zone) == 0 || (quality != 5 && quality != 9)) continue;
    const int16_t quarterMm = static_cast<int16_t>(
        byteAt(distance + 2 * zone) | byteAt(distance + 2 * zone + 1) << 8);
    const int16_t mm = quarterMm / 4;
    if (mm < kDepthMinMm || mm > kDepthMaxMm) continue;
    frame.mm[zone] = mm;
    ++frame.validZones;
    if (frame.nearestMm == 0 || mm < frame.nearestMm) frame.nearestMm = mm;
  }
  *out = frame;
  return true;
}
