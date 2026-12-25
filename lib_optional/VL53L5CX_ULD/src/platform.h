#pragma once

// Domino bus layer for ST's VL53L5CX driver. No Arduino include: also compiled
// by test/native-candidate.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// What the driver needs from the robot. The firmware puts Wire1 behind it, the
// tests a simulated sensor. Each transfer is one complete I2C transaction.
struct DepthPort {
  virtual bool write(uint8_t address7, const uint8_t *data, size_t length) = 0;
  virtual bool writeRead(uint8_t address7, const uint8_t *out, size_t outLength,
                         uint8_t *in, size_t inLength) = 0;
  virtual void delayMs(uint32_t ms) = 0;
  virtual uint32_t nowMs() = 0;
  virtual void enable(bool on) = 0;     // LPn: true = released, false = pulled low
  virtual bool dataSignalled() = 0;     // INT seen since the last call
  virtual bool motionSensorUpset() = 0; // the MPU6050 on the same bus has trouble
 protected:
  ~DepthPort() {}
};

typedef struct {
  uint16_t address;  // 8-bit form, as ST uses it
  DepthPort *port;
  uint32_t startedMs;
  uint32_t limitMs;  // the whole job must end within this time
  bool aborted;      // set on the first lasting error; every later call fails at once
} VL53L5CX_Platform;

// Bytes of data in one transaction, plus 2 bytes of register address.
#ifndef DOMINO_DEPTH_I2C_CHUNK
#define DOMINO_DEPTH_I2C_CHUNK 62
#endif

// Only distance, target count and target status are read: 320 bytes a frame or less.
#define VL53L5CX_NB_TARGET_PER_ZONE 1U
#define VL53L5CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
#define VL53L5CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L5CX_DISABLE_MOTION_INDICATOR

#define PROCESSOR_LITTLE_ENDIAN
#define SWAP_UINT16(x) (x)
#define SWAP_UINT32(x) (x)

uint8_t RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *value);
uint8_t WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t value);
uint8_t RdMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
uint8_t WrMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
void SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t WaitMs(VL53L5CX_Platform *p, uint32_t ms);
