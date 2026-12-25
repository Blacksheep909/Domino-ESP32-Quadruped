#pragma once

// GPIO map of Domino PCB V1.2B (the same as V1.1B), in one place, with
// compile-time checks that no two functions share a pin. Every pin can be
// moved with a build flag except the relay, which is a copper trace.
// No Arduino include: also compiled by test/native-candidate.

// Which board this firmware was built for (platformio.ini). Reported at boot
// and to Studio.
#if defined(DOMINO_BOARD_V11B) && DOMINO_BOARD_V11B
#define DOMINO_BOARD_NAME "V1.1B"
#else
#define DOMINO_BOARD_NAME "V1.2B"
#endif

// Hard-wired on the PCB to the KY-019 relay IN. The relay contact feeds the
// PCA9685 servo terminal, so it powers the leg servos and the antennas.
constexpr int kServoRelayPin = 27;

// Receiver UART and servo I2C bus (crsf.h and the board's SDA / SCL; checked
// against those in main.cpp).
constexpr int kReceiverRxPin = 16;
constexpr int kReceiverTxPin = 17;
constexpr int kServoSdaPin = 21;
constexpr int kServoSclPin = 22;

// Head I2C bus: MPU6050, two SSD1309 screens and the VL53L5CX.
#ifndef DOMINO_IMU_SDA_PIN
#define DOMINO_IMU_SDA_PIN 32
#endif
#ifndef DOMINO_IMU_SCL_PIN
#define DOMINO_IMU_SCL_PIN 33
#endif

// MAX98357A amplifier.
#ifndef DOMINO_AUDIO_BCLK_PIN
#define DOMINO_AUDIO_BCLK_PIN 26
#endif
#ifndef DOMINO_AUDIO_LRC_PIN
#define DOMINO_AUDIO_LRC_PIN 25
#endif
#ifndef DOMINO_AUDIO_DIN_PIN
#define DOMINO_AUDIO_DIN_PIN 23
#endif

// VL53L5CX depth sensor. INT is an input and LPn is only pulled low or let go,
// never driven high (src/depth_sensor.cpp). A build without
// DOMINO_DEPTH_ENABLED reserves the pins and does not touch them.
#ifndef DOMINO_DEPTH_INT_PIN
#define DOMINO_DEPTH_INT_PIN 19
#endif
#ifndef DOMINO_DEPTH_LPN_PIN
#define DOMINO_DEPTH_LPN_PIN 18
#endif

// Analog inputs: battery divider and ACS712.
#ifndef DOMINO_VOLTAGE_ADC_PIN
#define DOMINO_VOLTAGE_ADC_PIN 36
#endif
#ifndef DOMINO_CURRENT_ADC_PIN
#define DOMINO_CURRENT_ADC_PIN 39
#endif

// LED+ of the lighted power switch (LED- goes to ground).
#ifndef DOMINO_STATUS_LED_PIN
#define DOMINO_STATUS_LED_PIN 2
#endif

namespace board_pins {
// C++11 constexpr: single-expression recursion.
constexpr bool contains(int pin, const int *pins, int count) {
  return count > 0 && (pins[0] == pin || contains(pin, pins + 1, count - 1));
}
constexpr bool allDifferent(const int *pins, int count) {
  return count < 2 || (!contains(pins[0], pins + 1, count - 1) &&
                       allDifferent(pins + 1, count - 1));
}
// GPIO 34-39 are input only; 6-11 belong to the flash chip; 1 and 3 are USB.
constexpr bool canDrive(int pin) {
  return pin >= 0 && pin < 34 && !(pin >= 6 && pin <= 11) && pin != 1 && pin != 3;
}
// ADC2 stops working while Wi-Fi is on, so analog inputs must be on ADC1.
constexpr bool isAdc1(int pin) { return pin >= 32 && pin <= 39; }

constexpr int kUsed[] = {
    1, 3,  // USB serial
    kServoRelayPin, kReceiverRxPin, kReceiverTxPin, kServoSdaPin, kServoSclPin,
    DOMINO_IMU_SDA_PIN, DOMINO_IMU_SCL_PIN,
    DOMINO_AUDIO_BCLK_PIN, DOMINO_AUDIO_LRC_PIN, DOMINO_AUDIO_DIN_PIN,
    DOMINO_DEPTH_INT_PIN, DOMINO_DEPTH_LPN_PIN,
    DOMINO_VOLTAGE_ADC_PIN, DOMINO_CURRENT_ADC_PIN,
    DOMINO_STATUS_LED_PIN,
#ifdef DOMINO_IMU_POWER_PIN
    DOMINO_IMU_POWER_PIN,
#endif
};

static_assert(DOMINO_AUDIO_BCLK_PIN != kServoRelayPin &&
              DOMINO_AUDIO_LRC_PIN != kServoRelayPin &&
              DOMINO_AUDIO_DIN_PIN != kServoRelayPin,
              "GPIO27 is hard-wired to the servo relay on the Domino PCB; move the amplifier wire.");
static_assert(allDifferent(kUsed, sizeof(kUsed) / sizeof(kUsed[0])),
              "Two Domino functions are assigned to the same GPIO.");
static_assert(canDrive(DOMINO_AUDIO_BCLK_PIN) && canDrive(DOMINO_AUDIO_LRC_PIN) &&
              canDrive(DOMINO_AUDIO_DIN_PIN) && canDrive(DOMINO_STATUS_LED_PIN) &&
              canDrive(DOMINO_IMU_SDA_PIN) && canDrive(DOMINO_IMU_SCL_PIN) &&
              canDrive(DOMINO_DEPTH_LPN_PIN),
              "An output is assigned to a GPIO that cannot drive it.");
static_assert(isAdc1(DOMINO_VOLTAGE_ADC_PIN) && isAdc1(DOMINO_CURRENT_ADC_PIN),
              "Battery voltage and current must use ADC1 pins (GPIO 32-39).");
}  // namespace board_pins
