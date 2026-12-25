#pragma once

#include <stdint.h>

// VL53L5CX depth sensor in the head (INT GPIO 19, LPn GPIO 18, head I2C bus).
// Only in builds with -DDOMINO_DEPTH_ENABLED=1 (pio run -e esp32dev-depth).
// Reported in LIVE; nothing in the robot acts on it.
#ifndef DOMINO_DEPTH_ENABLED
#define DOMINO_DEPTH_ENABLED 0
#endif

#if DOMINO_DEPTH_ENABLED && !defined(DOMINO_SIL)
struct DepthReport {
  const char *state;
  uint8_t restarts;
  uint32_t frames;
  bool fresh;          // the values below are less than a second old
  uint8_t validZones;  // of 64
  int16_t nearestMm;   // 0 = nothing in range
};
void depthSensorBegin();  // after imuInit()
DepthReport depthSensorReport(uint32_t now);
#endif
