#include "platform.h"

namespace {
constexpr int kTries = 3;

bool mayGoOn(VL53L5CX_Platform *p) {
  if (!p->aborted && (p->port->motionSensorUpset() || p->port->nowMs() - p->startedMs > p->limitMs)) {
    p->aborted = true;
  }
  return !p->aborted;
}
uint8_t address7(const VL53L5CX_Platform *p) { return static_cast<uint8_t>(p->address >> 1); }
}  // namespace

uint8_t WrMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
  uint8_t block[DOMINO_DEPTH_I2C_CHUNK + 2];
  for (uint32_t at = 0; at < size;) {
    if (!mayGoOn(p)) return 1;
    const uint32_t part = size - at < DOMINO_DEPTH_I2C_CHUNK ? size - at : DOMINO_DEPTH_I2C_CHUNK;
    block[0] = static_cast<uint8_t>((reg + at) >> 8);
    block[1] = static_cast<uint8_t>(reg + at);
    memcpy(block + 2, values + at, part);
    bool sent = false;
    for (int i = 0; i < kTries && !sent; ++i) {
      if (i) p->port->delayMs(1);
      sent = p->port->write(address7(p), block, part + 2);
    }
    if (!sent) { p->aborted = true; return 1; }
    at += part;
  }
  return 0;
}

uint8_t RdMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
  for (uint32_t at = 0; at < size;) {
    if (!mayGoOn(p)) break;
    const uint32_t part = size - at < DOMINO_DEPTH_I2C_CHUNK ? size - at : DOMINO_DEPTH_I2C_CHUNK;
    const uint8_t from[2] = {static_cast<uint8_t>((reg + at) >> 8), static_cast<uint8_t>(reg + at)};
    bool got = false;
    for (int i = 0; i < kTries && !got; ++i) {
      if (i) p->port->delayMs(1);
      got = p->port->writeRead(address7(p), from, 2, values + at, part);
    }
    if (!got) p->aborted = true;
    else at += part;
  }
  if (p->aborted) memset(values, 0, size);  // never leave stale bytes for the caller
  return p->aborted ? 1 : 0;
}

uint8_t RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *value) { return RdMulti(p, reg, value, 1); }
uint8_t WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t value) { return WrMulti(p, reg, &value, 1); }

void SwapBuffer(uint8_t *buffer, uint16_t size) {
  for (uint32_t i = 0; i + 3 < size; i += 4) {
    const uint8_t a = buffer[i], b = buffer[i + 1];
    buffer[i] = buffer[i + 3];
    buffer[i + 1] = buffer[i + 2];
    buffer[i + 2] = b;
    buffer[i + 3] = a;
  }
}

uint8_t WaitMs(VL53L5CX_Platform *p, uint32_t ms) {
  if (!mayGoOn(p)) return 1;
  p->port->delayMs(ms);
  return 0;
}
