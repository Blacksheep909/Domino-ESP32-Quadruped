#if DOMINO_DEPTH_ENABLED

#include "depth_driver.h"

namespace {
constexpr uint32_t kPowerUpWaitMs = 1500;
constexpr uint8_t kSearches = 3;            // then the sensor counts as not fitted
constexpr uint32_t kSearchPauseMs = 2000;
constexpr uint32_t kStartLimitMs = 20000;   // includes sending the sensor its 84 KB program
constexpr uint32_t kReadLimitMs = 200;
constexpr uint32_t kShortestPollMs = 20;
constexpr uint32_t kLongestPollMs = 100;    // also works with INT not connected
constexpr uint32_t kNoFrameMs = 2000;
constexpr uint8_t kErrorsInARow = 5;
constexpr uint8_t kRestarts = 3;
constexpr uint32_t kRestartPauseMs = 5000;  // doubles each time
constexpr uint8_t kFramesPerSecond = 5;
constexpr uint32_t kIntegrationMs = 20;
}  // namespace

const char *depthStateName(DepthState state) {
  switch (state) {
    case DepthState::Waiting: return "starting";
    case DepthState::Running: return "running";
    case DepthState::NotFound: return "not found";
    case DepthState::WrongDevice: return "wrong device";
    case DepthState::Stopped: return "stopped";
    case DepthState::NoHeadBus: return "no head bus";
  }
  return "";
}

void DepthDriver::newJob(uint32_t limitMs) {
  dev_.platform.startedMs = port_.nowMs();
  dev_.platform.limitMs = limitMs;
  dev_.platform.aborted = false;
}

void DepthDriver::waitThenRetry(uint32_t ms) {
  port_.enable(false);
  state_ = DepthState::Waiting;
  waitFromMs_ = port_.nowMs();
  waitMs_ = ms;
}

void DepthDriver::giveUp(DepthState why) {
  port_.enable(false);
  state_ = why;
}

void DepthDriver::begin() {
  dev_.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
  dev_.platform.port = &port_;
  waitThenRetry(kPowerUpWaitMs);
}

void DepthDriver::fail() {
  if (port_.motionSensorUpset() || restarts_ >= kRestarts) return giveUp(DepthState::Stopped);
  waitThenRetry(kRestartPauseMs << restarts_);
  ++restarts_;
}

bool DepthDriver::configure() {
  uint8_t status = vl53l5cx_init(&dev_);
  if (!status) status = vl53l5cx_set_resolution(&dev_, VL53L5CX_RESOLUTION_8X8);
  if (!status) status = vl53l5cx_set_ranging_mode(&dev_, VL53L5CX_RANGING_MODE_AUTONOMOUS);
  if (!status) status = vl53l5cx_set_integration_time_ms(&dev_, kIntegrationMs);
  if (!status) status = vl53l5cx_set_ranging_frequency_hz(&dev_, kFramesPerSecond);
  if (!status) status = vl53l5cx_start_ranging(&dev_);
  return !status && !dev_.platform.aborted && dev_.data_read_size <= sizeof(dev_.temp_buffer);
}

void DepthDriver::tryToStart() {
  if (port_.motionSensorUpset()) return giveUp(DepthState::Stopped);
  port_.enable(true);
  port_.delayMs(10);
  newJob(kStartLimitMs);
  uint8_t alive = 0;
  const bool answered = vl53l5cx_is_alive(&dev_, &alive) == VL53L5CX_STATUS_OK;
  if (!answered) {
    if (port_.motionSensorUpset()) return giveUp(DepthState::Stopped);
    if (++searches_ >= kSearches) return giveUp(DepthState::NotFound);
    return waitThenRetry(kSearchPauseMs);
  }
  if (!alive) return giveUp(DepthState::WrongDevice);
  if (!configure()) return fail();
  errors_ = 0;
  searches_ = 0;
  state_ = DepthState::Running;
  frameAtMs_ = polledAtMs_ = port_.nowMs();
}

void DepthDriver::readFrame() {
  newJob(kReadLimitMs);
  uint8_t ready = 0;
  if (vl53l5cx_check_data_ready(&dev_, &ready)) {
    ++errors_;
    return;
  }
  if (!ready) return;
  if (RdMulti(&dev_.platform, 0, dev_.temp_buffer, dev_.data_read_size) ||
      !depthParseFrame(dev_.temp_buffer, dev_.data_read_size, &frame_)) {
    ++errors_;
    return;
  }
  errors_ = 0;
  ++frames_;
  frameAtMs_ = port_.nowMs();
}

void DepthDriver::step() {
  const uint32_t now = port_.nowMs();
  if (state_ == DepthState::Waiting) {
    if (now - waitFromMs_ >= waitMs_) tryToStart();
    return;
  }
  if (state_ != DepthState::Running) return;
  if (port_.motionSensorUpset()) return giveUp(DepthState::Stopped);
  const uint32_t sincePoll = now - polledAtMs_;
  if (sincePoll >= kShortestPollMs && (port_.dataSignalled() || sincePoll >= kLongestPollMs)) {
    polledAtMs_ = now;
    readFrame();
  }
  if (errors_ >= kErrorsInARow || port_.nowMs() - frameAtMs_ > kNoFrameMs) fail();
}

#endif
