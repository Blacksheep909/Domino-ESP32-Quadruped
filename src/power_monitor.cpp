#include "power_monitor.h"

#include <Wire.h>
#include <math.h>

#include "acs712_math.h"
#include "board_pins.h"
#include "power_monitor_math.h"
#include "servo_relay_guard.h"

// The Domino PCB carries the SpotMicro-style 0-25 V divider module on
// ESP32 SENSOR_VP / GPIO36. The bare 30 kOhm / 7.5 kOhm module is 5:1, which is
// the fallback below. PCB V1.2B adds 10 kOhm (R3) from S to GND, across the
// 7.5 kOhm leg: 30 k over 4.286 k is 8:1 (16.8 V -> 2.10 V at the pin), set in
// platformio.ini.
#ifndef DOMINO_VOLTAGE_MONITOR_ENABLED
#define DOMINO_VOLTAGE_MONITOR_ENABLED 1
#endif
#ifndef DOMINO_VOLTAGE_DIVIDER_RATIO_MILLI
#define DOMINO_VOLTAGE_DIVIDER_RATIO_MILLI 5000
#endif
#ifndef DOMINO_VOLTAGE_CALIBRATION_PPM
#define DOMINO_VOLTAGE_CALIBRATION_PPM 1000000
#endif

// Optional INA226 support remains available for measured current and power.
#ifndef DOMINO_POWER_MONITOR_ENABLED
#define DOMINO_POWER_MONITOR_ENABLED 0
#endif
#ifndef DOMINO_POWER_MONITOR_ADDRESS
#define DOMINO_POWER_MONITOR_ADDRESS 0x40
#endif
#ifndef DOMINO_POWER_SHUNT_MICRO_OHMS
#define DOMINO_POWER_SHUNT_MICRO_OHMS 2000
#endif
#ifndef DOMINO_POWER_MAX_CURRENT_MILLIAMPS
#define DOMINO_POWER_MAX_CURRENT_MILLIAMPS 30000
#endif

#if DOMINO_CURRENT_SENSOR_ENABLED && DOMINO_POWER_MONITOR_ENABLED
#error "Enable either the ACS712 (DOMINO_CURRENT_SENSOR_ENABLED) or the INA226, not both."
#endif
#if DOMINO_CURRENT_SENSOR_ENABLED && !DOMINO_SERVO_RELAY_ENABLED
#error "The ACS712 zero reading needs servo power off at boot: enable DOMINO_SERVO_RELAY_ENABLED."
#endif

namespace {
constexpr uint8_t kConfigurationRegister = 0x00;
constexpr uint8_t kBusVoltageRegister = 0x02;
constexpr uint8_t kPowerRegister = 0x03;
constexpr uint8_t kCurrentRegister = 0x04;
constexpr uint8_t kCalibrationRegister = 0x05;
constexpr uint16_t kContinuousConfiguration = 0x4127;
constexpr uint32_t kSampleIntervalMs = 100;
constexpr uint32_t kFreshMs = 500;
constexpr uint8_t kAdcSamples = 16;

PowerMonitorSample latest{};
uint32_t lastAttemptMs = 0;
PowerMonitorScale scale{};
bool inaOnline = false;
bool servoPowerOn = false;
#if DOMINO_CURRENT_SENSOR_ENABLED
Acs712Zero currentZero(DOMINO_CURRENT_ZERO_MV, DOMINO_CURRENT_ZERO_TOLERANCE_MV);
#endif

bool writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(DOMINO_POWER_MONITOR_ADDRESS);
  Wire.write(reg);
  Wire.write(static_cast<uint8_t>(value >> 8));
  Wire.write(static_cast<uint8_t>(value & 0xff));
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t reg, uint16_t *value) {
  if (!value) return false;
  Wire.beginTransmission(DOMINO_POWER_MONITOR_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(
      static_cast<uint8_t>(DOMINO_POWER_MONITOR_ADDRESS), static_cast<uint8_t>(2)) != 2) return false;
  *value = static_cast<uint16_t>(Wire.read()) << 8;
  *value |= static_cast<uint16_t>(Wire.read());
  return true;
}

bool configureIna226() {
#if DOMINO_POWER_MONITOR_ENABLED
  return scale.valid && writeRegister(kConfigurationRegister, kContinuousConfiguration) &&
      writeRegister(kCalibrationRegister, scale.calibration);
#else
  return false;
#endif
}
}  // namespace

void powerMonitorBegin() {
  latest = PowerMonitorSample{};
#if DOMINO_VOLTAGE_MONITOR_ENABLED
  pinMode(DOMINO_VOLTAGE_ADC_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(DOMINO_VOLTAGE_ADC_PIN, ADC_11db);
  latest.online = true;
#endif
#if DOMINO_CURRENT_SENSOR_ENABLED
  pinMode(DOMINO_CURRENT_ADC_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(DOMINO_CURRENT_ADC_PIN, ADC_11db);
#endif
#if DOMINO_POWER_MONITOR_ENABLED
  const float shuntOhms = static_cast<float>(DOMINO_POWER_SHUNT_MICRO_OHMS) / 1000000.0f;
  const float maximumCurrentA = static_cast<float>(DOMINO_POWER_MAX_CURRENT_MILLIAMPS) / 1000.0f;
  scale = makeIna226Scale(shuntOhms, maximumCurrentA);
  inaOnline = configureIna226();
  latest.online = latest.online || inaOnline;
#endif
}

void powerMonitorUpdate(uint32_t now) {
  if (now - lastAttemptMs < kSampleIntervalMs) return;
  lastAttemptMs = now;

  latest.voltageValid = false;
  latest.currentValid = false;
  latest.powerValid = false;

#if DOMINO_VOLTAGE_MONITOR_ENABLED
  uint32_t adcTotalMv = 0;
  for (uint8_t index = 0; index < kAdcSamples; ++index) {
    adcTotalMv += analogReadMilliVolts(DOMINO_VOLTAGE_ADC_PIN);
  }
  latest.voltageV = dividerBatteryVoltageV(
      adcTotalMv / kAdcSamples,
      static_cast<float>(DOMINO_VOLTAGE_DIVIDER_RATIO_MILLI) / 1000.0f,
      static_cast<float>(DOMINO_VOLTAGE_CALIBRATION_PPM) / 1000000.0f);
  latest.voltageValid = isfinite(latest.voltageV) && latest.voltageV >= 0.0f &&
      latest.voltageV <= 25.5f;
#endif

#if DOMINO_CURRENT_SENSOR_ENABLED
  // Display only: nothing in the firmware acts on this current. The whole robot
  // runs through the sensor, so the zero taken at boot includes the electronics'
  // own draw and the published figure is the current above that.
  uint32_t currentTotalMv = 0;
  for (uint8_t index = 0; index < kAdcSamples; ++index) {
    currentTotalMv += analogReadMilliVolts(DOMINO_CURRENT_ADC_PIN);
  }
  const float currentPinMv = static_cast<float>(currentTotalMv) / kAdcSamples;
  currentZero.update(currentPinMv, servoPowerOn);
  if (currentZero.valid()) {
    const float currentA = acs712CurrentA(
        currentPinMv, currentZero.zeroMv(), DOMINO_CURRENT_MICROVOLT_PER_AMP / 1000.0f,
        DOMINO_CURRENT_SIGN, DOMINO_CURRENT_CALIBRATION_PPM / 1000000.0f);
    if (isfinite(currentA)) {
      // Studio discards the whole power record, voltage included, when the
      // current is negative, so noise around zero is published as zero.
      latest.currentA = fmaxf(0.0f, currentA);
      latest.currentValid = true;
      latest.powerW = latest.voltageValid ? latest.voltageV * latest.currentA : 0.0f;
      latest.powerValid = latest.voltageValid;
    }
  }
#endif

#if DOMINO_POWER_MONITOR_ENABLED
  if (!inaOnline) inaOnline = configureIna226();
  uint16_t busRaw = 0;
  uint16_t currentRaw = 0;
  uint16_t powerRaw = 0;
  if (inaOnline && (!readRegister(kBusVoltageRegister, &busRaw) ||
      !readRegister(kCurrentRegister, &currentRaw) ||
      !readRegister(kPowerRegister, &powerRaw))) {
    inaOnline = false;
  }
  if (inaOnline) {
#if !DOMINO_VOLTAGE_MONITOR_ENABLED
    latest.voltageV = ina226BusVoltageV(busRaw);
    latest.voltageValid = isfinite(latest.voltageV) && latest.voltageV >= 0.0f;
#endif
    latest.currentA = ina226CurrentA(currentRaw, scale);
    latest.powerW = ina226PowerW(powerRaw, scale);
    latest.currentValid = isfinite(latest.currentA);
    latest.powerValid = isfinite(latest.powerW);
  }
#endif

  latest.online = latest.online || inaOnline;
  latest.valid = latest.voltageValid || latest.currentValid || latest.powerValid;
  if (latest.valid) latest.timestampMs = now;
}

void powerMonitorSetServoPowerOn(bool on) { servoPowerOn = on; }

PowerMonitorSample powerMonitorSample(uint32_t now) {
  PowerMonitorSample sample = latest;
  if (!sample.valid || now - sample.timestampMs > kFreshMs) {
    sample.valid = false;
    sample.voltageValid = false;
    sample.currentValid = false;
    sample.powerValid = false;
  }
  return sample;
}
