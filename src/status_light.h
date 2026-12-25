#pragma once

#include <math.h>
#include <stdint.h>

// Light in the power switch. Pure logic; main.cpp writes the pin.
//   off          starting up
//   steady       running
//   slow blink   low battery (1 s on, 1 s off)
//   fast blink   fault (four blinks a second); outranks low battery

#ifndef DOMINO_STATUS_LED_ENABLED
#define DOMINO_STATUS_LED_ENABLED 0
#endif
// Pack voltage for the slow blink: 14.0 V is 3.5 V per cell on a 4S LiPo.
#ifndef DOMINO_BATTERY_LOW_MV
#define DOMINO_BATTERY_LOW_MV 14000
#endif

enum class StatusLight : uint8_t { Off, Steady, SlowBlink, FastBlink };

inline StatusLight statusLightFor(bool running, bool lowBattery, bool fault) {
  if (!running) return StatusLight::Off;
  if (fault) return StatusLight::FastBlink;
  return lowBattery ? StatusLight::SlowBlink : StatusLight::Steady;
}

inline bool statusLightLevel(StatusLight light, uint32_t now) {
  switch (light) {
    case StatusLight::Steady: return true;
    case StatusLight::SlowBlink: return now % 2000U < 1000U;
    case StatusLight::FastBlink: return now % 250U < 125U;
    case StatusLight::Off: break;
  }
  return false;
}

// Low-battery decision with a hold time, so servo load sag does not blink it,
// and hysteresis. Below 6 V no battery is connected (USB power only).
class LowBatteryMonitor {
 public:
  static constexpr uint32_t kHoldMs = 3000;

  explicit LowBatteryMonitor(float lowV) : lowV_(lowV) {}

  bool update(uint32_t now, bool valid, float voltageV) {
    if (!valid || !isfinite(voltageV)) {
      pending_ = false;
      return low_;
    }
    if (voltageV < 6.0f) {
      low_ = pending_ = false;
      return low_;
    }
    const bool change = low_ ? voltageV >= lowV_ + 0.4f : voltageV < lowV_;
    if (!change) {
      pending_ = false;
    } else if (!pending_) {
      pending_ = true;
      since_ = now;
    } else if (now - since_ >= kHoldMs) {
      low_ = !low_;
      pending_ = false;
    }
    return low_;
  }

 private:
  float lowV_;
  bool low_ = false;
  bool pending_ = false;
  uint32_t since_ = 0;
};
