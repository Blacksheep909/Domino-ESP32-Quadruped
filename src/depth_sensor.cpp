#include "depth_sensor.h"

#if DOMINO_DEPTH_ENABLED && !defined(DOMINO_SIL)

#include <Arduino.h>
#include <Wire.h>

#include "board_pins.h"
#include "depth_driver.h"
#include "head_bus.h"
#include "imu.h"

// Bus rules: the MPU6050 comes first. Each depth transfer is at most 64 bytes
// (about 1.6 ms at 400 kHz), then the bus is free again. If the MPU6050 starts
// to fail, or one transfer takes far too long, the depth sensor stays off until
// the robot restarts.

namespace {
constexpr uint32_t kTransferTooLongMs = 20;
constexpr uint32_t kMotionErrorWindowMs = 10000;
constexpr uint32_t kMotionErrorsAllowed = 4;

SemaphoreHandle_t busMutex = nullptr;
volatile bool intSeen = false;

// An unconnected INT pin can toggle without end, so the interrupt switches
// itself off and the depth task switches it on again after each look.
void IRAM_ATTR onInt() {
  gpio_intr_disable(static_cast<gpio_num_t>(DOMINO_DEPTH_INT_PIN));
  intSeen = true;
}

struct Wire1Port final : DepthPort {
  bool tooLong = false;
  uint32_t windowFromMs = 0;
  uint32_t errorsAtWindowStart = 0;

  bool finish(uint32_t startedMs, bool ok) {
    if (millis() - startedMs > kTransferTooLongMs) tooLong = true;
    return ok;
  }
  bool write(uint8_t address7, const uint8_t *data, size_t length) override {
    HeadBusLock lock;
    const uint32_t started = millis();
    Wire1.beginTransmission(address7);
    const bool queued = Wire1.write(data, length) == length;
    return finish(started, Wire1.endTransmission() == 0 && queued);
  }
  bool writeRead(uint8_t address7, const uint8_t *out, size_t outLength, uint8_t *in,
                 size_t inLength) override {
    HeadBusLock lock;
    const uint32_t started = millis();
    Wire1.beginTransmission(address7);
    Wire1.write(out, outLength);
    if (Wire1.endTransmission(false) != 0) return finish(started, false);
    const size_t got = Wire1.requestFrom(address7, inLength, true);
    const bool ok = got == inLength && Wire1.readBytes(in, inLength) == inLength;
    while (Wire1.available()) (void)Wire1.read();
    return finish(started, ok);
  }
  void delayMs(uint32_t ms) override { vTaskDelay(pdMS_TO_TICKS(ms)); }
  uint32_t nowMs() override { return millis(); }
  // Open drain: LPn is only ever pulled low or let go. The 47 kohm resistor on
  // the sensor board pulls it up to the sensor's own supply.
  void enable(bool on) override { digitalWrite(DOMINO_DEPTH_LPN_PIN, on ? HIGH : LOW); }
  bool dataSignalled() override {
    if (!intSeen) return false;
    intSeen = false;
    gpio_intr_enable(static_cast<gpio_num_t>(DOMINO_DEPTH_INT_PIN));
    return true;
  }
  bool motionSensorUpset() override {
    const uint32_t now = millis(), errors = imuI2cErrorCount();
    if (now - windowFromMs > kMotionErrorWindowMs) {
      windowFromMs = now;
      errorsAtWindowStart = errors;
    }
    return tooLong || imuQuarantined() || errors - errorsAtWindowStart > kMotionErrorsAllowed;
  }
};

Wire1Port port;
DepthDriver driver(port);
portMUX_TYPE reportMux = portMUX_INITIALIZER_UNLOCKED;
DepthReport latest = {"starting", 0, 0, false, 0, 0};
uint32_t latestFrameAtMs = 0;

void publish() {
  DepthReport next = {depthStateName(driver.state()), driver.restarts(), driver.frames(),
                      driver.state() == DepthState::Running && driver.frames() > 0,
                      driver.frame().validZones, driver.frame().nearestMm};
  portENTER_CRITICAL(&reportMux);
  latest = next;
  latestFrameAtMs = driver.frameAtMs();
  portEXIT_CRITICAL(&reportMux);
}

void depthTask(void *) {
  driver.begin();
  while (driver.state() == DepthState::Waiting || driver.state() == DepthState::Running) {
    driver.step();
    publish();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  // Not fitted, or given up: no more bus traffic. LPn stays low.
  detachInterrupt(DOMINO_DEPTH_INT_PIN);
  vTaskDelete(nullptr);
}
}  // namespace

HeadBusLock::HeadBusLock() : held_(busMutex && xSemaphoreTake(busMutex, portMAX_DELAY) == pdTRUE) {}
HeadBusLock::~HeadBusLock() {
  if (held_) xSemaphoreGive(busMutex);
}

void depthSensorBegin() {
  digitalWrite(DOMINO_DEPTH_LPN_PIN, LOW);
  pinMode(DOMINO_DEPTH_LPN_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(DOMINO_DEPTH_LPN_PIN, LOW);
  if (!imuOwnBus()) {
    latest.state = depthStateName(DepthState::NoHeadBus);
    return;
  }
  busMutex = xSemaphoreCreateMutex();  // passes its priority on, so the IMU task is not held up
  if (!busMutex) {
    latest.state = depthStateName(DepthState::Stopped);
    return;
  }
  pinMode(DOMINO_DEPTH_INT_PIN, INPUT);  // pulled up on the sensor board
  attachInterrupt(DOMINO_DEPTH_INT_PIN, onInt, FALLING);
  if (xTaskCreatePinnedToCore(depthTask, "depth", 6144, nullptr, 1, nullptr, 0) != pdPASS) {
    latest.state = depthStateName(DepthState::Stopped);
  }
}

DepthReport depthSensorReport(uint32_t now) {
  portENTER_CRITICAL(&reportMux);
  DepthReport report = latest;
  const uint32_t frameAt = latestFrameAtMs;
  portEXIT_CRITICAL(&reportMux);
  report.fresh = report.fresh && static_cast<int32_t>(now - frameAt) < 1000;
  return report;
}

#endif
