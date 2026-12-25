#pragma once

#include <math.h>
#include <stdint.h>

// ACS712-30A behind a resistor divider: pure conversion and zero calibration.
//
// 66 mV/A and 2.5 V at zero current (5 V supply), through 6.8k in series and
// 5.1k to ground (factor 5.1 / 11.9): 28.286 mV/A and 1071 mV at the ESP32 pin.
// On the Domino PCB the battery current enters at IP-, so the pin voltage goes DOWN
// when the robot draws current: sign -1.

#ifndef DOMINO_CURRENT_SENSOR_ENABLED
#define DOMINO_CURRENT_SENSOR_ENABLED 0
#endif
#ifndef DOMINO_CURRENT_MICROVOLT_PER_AMP
#define DOMINO_CURRENT_MICROVOLT_PER_AMP 28286
#endif
#ifndef DOMINO_CURRENT_ZERO_MV
#define DOMINO_CURRENT_ZERO_MV 1071
#endif
#ifndef DOMINO_CURRENT_ZERO_TOLERANCE_MV
#define DOMINO_CURRENT_ZERO_TOLERANCE_MV 100
#endif
// -1: pin voltage falls as discharge current rises. +1: it rises.
#ifndef DOMINO_CURRENT_SIGN
#define DOMINO_CURRENT_SIGN -1
#endif
#ifndef DOMINO_CURRENT_CALIBRATION_PPM
#define DOMINO_CURRENT_CALIBRATION_PPM 1000000
#endif
static_assert(DOMINO_CURRENT_SIGN == 1 || DOMINO_CURRENT_SIGN == -1,
              "DOMINO_CURRENT_SIGN must be 1 or -1.");
static_assert(DOMINO_CURRENT_MICROVOLT_PER_AMP > 0 && DOMINO_CURRENT_CALIBRATION_PPM > 0,
              "The current sensor scale must be positive.");

// Discharge current in amps (negative = into the battery). NAN when the pin
// voltage is outside what the sensor can produce (broken or missing wire).
inline float acs712CurrentA(float pinMv, float zeroMv, float mvPerAmp, int sign, float gain) {
  if (!isfinite(pinMv) || !isfinite(zeroMv) || !(mvPerAmp > 0.0f) || !(gain > 0.0f) ||
      pinMv < 50.0f || pinMv > 2300.0f) return NAN;
  return static_cast<float>(sign) * (pinMv - zeroMv) / mvPerAmp * gain;
}

// Finds the zero-current voltage while servo power is off. Feed one averaged
// reading per call. It accepts kReadings steady readings near the nominal
// value, once; anything else starts over and no current is reported.
class Acs712Zero {
 public:
  static constexpr uint8_t kSettleReadings = 3;
  static constexpr uint8_t kReadings = 10;
  static constexpr float kMaximumSpreadMv = 20.0f;

  Acs712Zero(float nominalMv, float toleranceMv)
      : nominalMv_(nominalMv), toleranceMv_(toleranceMv) {}

  bool valid() const { return valid_; }
  float zeroMv() const { return zeroMv_; }

  void update(float pinMv, bool servoPowerOn) {
    if (valid_) return;
    if (servoPowerOn || !isfinite(pinMv)) {
      restart();
      return;
    }
    if (settle_ < kSettleReadings) {
      ++settle_;
      return;
    }
    if (count_ == 0 || pinMv < minimum_) minimum_ = pinMv;
    if (count_ == 0 || pinMv > maximum_) maximum_ = pinMv;
    total_ += pinMv;
    if (++count_ < kReadings) return;
    const float mean = total_ / kReadings;
    if (fabsf(mean - nominalMv_) <= toleranceMv_ && maximum_ - minimum_ <= kMaximumSpreadMv) {
      zeroMv_ = mean;
      valid_ = true;
    } else {
      restart();
    }
  }

 private:
  void restart() {
    settle_ = count_ = 0;
    total_ = 0.0f;
  }

  float nominalMv_;
  float toleranceMv_;
  float zeroMv_ = 0.0f;
  float total_ = 0.0f;
  float minimum_ = 0.0f;
  float maximum_ = 0.0f;
  uint8_t settle_ = 0;
  uint8_t count_ = 0;
  bool valid_ = false;
};
