#pragma once

// VL53L5CX depth sensor: finding it, starting it, reading it and giving up.
// No Arduino include: also compiled by test/native-candidate. The hardware side
// is src/depth_sensor.cpp.

#include "depth_frame.h"
#include "vl53l5cx_api.h"

enum class DepthState : uint8_t {
  Waiting,      // before the first attempt, or between attempts
  Running,
  NotFound,     // nothing answers at address 0x29; left alone until restart
  WrongDevice,  // something else answers at 0x29; left alone until restart
  Stopped,      // gave up after errors, or to protect the motion sensor
  NoHeadBus,    // the MPU6050 is not on the head bus, so the sensor is not used
};
const char *depthStateName(DepthState state);

class DepthDriver {
 public:
  explicit DepthDriver(DepthPort &port) : port_(port) {}
  void begin();
  // Call every 10 ms or so. An attempt to start the sensor takes a few seconds
  // and returns when it is done.
  void step();
  DepthState state() const { return state_; }
  uint32_t frames() const { return frames_; }
  uint8_t restarts() const { return restarts_; }
  const DepthFrame &frame() const { return frame_; }
  uint32_t frameAtMs() const { return frameAtMs_; }

 private:
  bool configure();
  void tryToStart();
  void readFrame();
  void fail();
  void giveUp(DepthState why);
  void waitThenRetry(uint32_t ms);
  void newJob(uint32_t limitMs);

  DepthPort &port_;
  VL53L5CX_Configuration dev_ = {};
  DepthState state_ = DepthState::Waiting;
  uint32_t waitFromMs_ = 0, waitMs_ = 0;
  uint32_t polledAtMs_ = 0, frameAtMs_ = 0;
  uint32_t frames_ = 0;
  uint8_t searches_ = 0, restarts_ = 0, errors_ = 0;
  DepthFrame frame_ = {};
};
