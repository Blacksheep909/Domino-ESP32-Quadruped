#pragma once

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include "manual_control_guard.h"

enum class LiveRobotState : uint8_t {
  Disarmed,
  Armed,
  Estopped,
  Watchdog,
  Fault,
};

struct LiveRobotPoseSnapshot {
  float rollDeg = 0.0f;
  float pitchDeg = 0.0f;
  float yawDeg = 0.0f;
  float heightMm = 0.0f;
};

void liveRobotEndpointBegin(Adafruit_PWMServoDriver &driver);
void liveRobotEndpointLoop(uint32_t now, Adafruit_PWMServoDriver &driver);
// USB maintenance mode forwards bytes to the receiver UART. It is entered only
// by an explicit USB command while disarmed and ends on a power cycle.
bool liveRobotEndpointReceiverPassthroughActive();
void liveRobotEndpointReceiverPassthroughLoop();
void liveRobotEndpointSetExpectedPose(const LiveRobotPoseSnapshot &pose);
void liveRobotEndpointSetExpectedFootTarget(uint8_t legIndex, float xMm, float yMm, float zMm);
void liveRobotEndpointSetControlState(uint8_t bodyMode, bool awaitingStickCenter);
// Servo-power relay state for the telemetry diagnostics ("servoPower"): a
// string literal from ServoRelayGuard::statusName().
void liveRobotEndpointSetServoPower(const char *status);
LiveRobotState liveRobotEndpointState();
bool liveRobotEndpointAllowsLocomotion();
// The CRSF receiver remains usable without a PC. LIVE can explicitly inhibit
// that path through its safety and calibration state machines.
bool liveRobotEndpointAllowsRadioControl();
bool liveRobotEndpointCalibrationOwnsOutputs();
LiveManualControlSnapshot liveRobotEndpointManualControl();
