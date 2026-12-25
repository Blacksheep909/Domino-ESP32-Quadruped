#include <Arduino.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <chrono>
#include <thread>
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "crsf.h"
#include "Adafruit_PWMServoDriver.h"
#include "gait_profile.h"
#include "leg_controller.h"
#include "manual_control_guard.h"
#include "servo_relay_guard.h"
#include "calibration_lease.h"
#include "motion_smoothing.h"
#include "power_monitor_math.h"
#include "power_fault_guard.h"
#include "sim_pwm.h"
#include "servo_calibration.h"
#include "Ramp.h"

void setup();
void loop();

extern "C" int dominoSilBodyMode();
extern "C" float dominoSilTargetZ();
extern "C" float dominoSilPoseZ();
extern "C" bool dominoSilTiltActive();
#if DOMINO_SERVO_RELAY_ENABLED
extern "C" bool dominoSilServoPowerOn();
#endif
extern "C" float dominoSilRideHeightMm();
extern "C" bool dominoSilGaitActive();
extern "C" bool dominoSilMotionInputArmed();
extern "C" float dominoSilGaitPhaseRad();
extern "C" float dominoSilGaitForwardCommand();
extern "C" float dominoSilGaitTurnCommand();
extern "C" float dominoSilLegCommandX(int legIndex);
extern "C" float dominoSilLegCommandY(int legIndex);
extern "C" float dominoSilLegCommandZ(int legIndex);
extern "C" float dominoSilBodyRollDeg();
extern "C" float dominoSilBodyPitchDeg();
extern "C" float dominoSilBodyYawDeg();

namespace {
constexpr uint32_t kStepMs = 5;
constexpr uint32_t kFrameIntervalMs = 20;
// Match the production 20 ms control loop so the rendered CAD receives every
// commanded servo frame instead of visibly stepping at 20 Hz.
constexpr uint32_t kTelemetryIntervalMs = 20;
// Scenario timeline. Mode changes are deliberately slow and two-stage in the
// firmware (land, then hand off through a neutral pose, each at least 0.35 s and
// scaled by foot travel), and the published mode is TRANSITION until a handoff
// finishes. The timeline leaves room for each one with the sticks centred.
constexpr uint32_t kCarefulMotionMs = 11000;  // forward command once careful walk is active
constexpr uint32_t kTrotRequestMs = 12000;    // SC high: careful -> trot handoff begins
constexpr uint32_t kTrotMotionMs = 16300;     // sticks move once the handoff has finished
// (the crawl lands from a weight-shifted stance, then the feet move out to the
// wider, lower trot stance (60 mm, 245 mm since firmware 0.8.30): ~3.6 s)
constexpr uint32_t kLinkDropMs = 17800;       // link lost: failsafe stow follows
constexpr uint32_t kScenarioDurationMs = 22800;  // failsafe stow takes ~3.5 s after the link drop
constexpr uint32_t kLoopPeriodMs = 23300;
constexpr int kRideHeightChannelIndex = 2;  // Boxer left-stick vertical / CRSF CH3.
#if defined(_WIN32) && !defined(CREATE_WAITABLE_TIMER_HIGH_RESOLUTION)
constexpr DWORD CREATE_WAITABLE_TIMER_HIGH_RESOLUTION = 0x00000002;
#endif
constexpr uint8_t kServoChannels[12] = {0, 1, 2, 3, 4, 15, 14, 7, 8, 9, 10, 11};

// Zero trims and the canonical CAD directions: the neutral reference the
// transform tests below are written against. The compiled default profile
// also has zero trims, but turns the left hips the other way round.
ServoCalibrationProfile cadBasisProfile() {
  ServoCalibrationProfile profile = defaultServoCalibrationProfile();
  for (ServoCalibrationJoint &joint : profile.joints) {
    joint.offsetDeg = 0.0f;
    joint.direction = servoCalibrationDefaultDirection(joint.logicalChannel);
  }
  return profile;
}

bool validateCalibrationMath() {
  ServoCalibrationProfile profile = cadBasisProfile();
  if (!validateServoCalibrationProfile(profile)) {
    std::cerr << "FAIL: default servo calibration profile is invalid\n";
    return false;
  }
  ServoCalibrationProfile reviewedProfile = defaultServoCalibrationProfile();
  const float reviewedOffsets[DOMINO_DRIVEN_JOINT_COUNT] = {
      -1.0f, 2.0f, -3.0f, 4.0f, -5.5f, 6.0f,
      -7.0f, 8.5f, -9.0f, 0.0f, 10.0f, -11.0f,
  };
  for (uint8_t index = 0; index < DOMINO_DRIVEN_JOINT_COUNT; ++index) {
    reviewedProfile.joints[index].offsetDeg = reviewedOffsets[index];
  }
  if (!validateServoCalibrationProfile(reviewedProfile)) {
    std::cerr << "FAIL: reviewed browser calibration profile is invalid in firmware\n";
    return false;
  }
  ServoCalibrationJoint *flUpper = nullptr;
  for (ServoCalibrationJoint &joint : profile.joints) {
    if (joint.logicalChannel == 1) flUpper = &joint;
  }
  if (flUpper == nullptr) return false;
  flUpper->offsetDeg = 3.0f;
  flUpper->minimumDeg = -10.0f;
  flUpper->maximumDeg = 20.0f;
  const float neutral = servoCalibrationNeutralDeg(1);
  const float normal = applyServoCalibration(profile, 1, neutral - 12.0f);
  flUpper->direction = 1;
  const float inverted = applyServoCalibration(profile, 1, neutral - 12.0f);
  const bool transformOk = fabsf(normal - (neutral - 9.0f)) < 0.01f &&
                           fabsf(inverted - (neutral + 15.0f)) < 0.01f;
  // Invert the active offset/direction, including user travel clipping. A
  // model angle is a limited command, never a measurement or unclipped wish.
  const bool modelTransformOk =
      fabsf(servoCalibrationModelAngle(profile, 1, inverted) - (neutral - 12.0f)) < 0.01f &&
      fabsf(servoCalibrationModelAngle(profile, 1,
          applyServoCalibration(profile, 1, neutral - 40.0f)) - (neutral - 20.0f)) < 0.01f;
  profile.joints[0].channel = 15;
  profile.joints[11].channel = 0;
  const bool remapAccepted = validateServoCalibrationProfile(profile) &&
                             servoCalibrationPhysicalChannel(profile, 0) == 15 &&
                             servoCalibrationPhysicalChannel(profile, 15) == 0;
  Adafruit_PWMServoDriver calibrationDriver;
  simResetServoOutputs();
  setServoOutputsEnabled(calibrationDriver, true);
  const bool profileActivated = setServoCalibrationProfile(profile);
  moveLegFL(calibrationDriver, 0.0f, 60.0f, 200.0f);
  const bool runtimeRouted = profileActivated &&
                             simServoWriteCount(15) > 0 &&
                             simServoWriteCount(0) == 0;
  ServoCalibrationProfile clippedProfile = cadBasisProfile();
  clippedProfile.joints[0].offsetDeg = 30.0f;
  setServoCalibrationProfile(clippedProfile);
  commandCalibrationServoAngle(calibrationDriver, 0, 0, 170.0f);
  const bool hardLimitVisible = fabsf(commandedServoAnglesDeg()[0] - 156.0f) < 0.001f &&
      fabsf(commandedModelServoAnglesDeg()[0] - 126.0f) < 0.001f;
  // The pure-kinematics scenarios below compare raw servo commands with the
  // CAD neutral pose, so they run on the CAD basis rather than the baseline.
  setServoCalibrationProfile(cadBasisProfile());
  simResetServoOutputs();
  profile.joints[1].channel = profile.joints[0].channel;
  const bool duplicateRejected = !validateServoCalibrationProfile(profile);
  profile = defaultServoCalibrationProfile();
  profile.joints[1].logicalChannel = profile.joints[0].logicalChannel;
  const bool duplicateLogicalRejected = !validateServoCalibrationProfile(profile);
  if (!transformOk || !modelTransformOk || !hardLimitVisible || !remapAccepted || !runtimeRouted ||
      !duplicateRejected || !duplicateLogicalRejected) {
    std::cerr << "FAIL: calibration transform or logical-to-physical channel validation failed\n";
  }
  return transformOk && modelTransformOk && hardLimitVisible && remapAccepted && runtimeRouted &&
         duplicateRejected && duplicateLogicalRejected;
}

bool validateGaitProfiles() {
  const GaitProfile original = gaitProfile();
  GaitProfile candidate = defaultGaitProfile();
  strcpy(candidate.name, "SIL profile");
  strcpy(candidate.settings.preset, "custom");
  candidate.settings.cadenceHz = 1.25f;
  candidate.settings.strideMm = 72.0f;
  candidate.settings.stanceWidthMm = 44.0f;
  candidate.settings.touchdownXMm = -24.0f;
  candidate.settings.maxForwardScale = 0.6f;
  candidate.settings.maxTurnScale = 0.4f;
  const bool accepted = validateGaitProfile(candidate) && setGaitProfile(candidate) &&
      fabsf(gaitProfile().settings.cadenceHz - 1.25f) < 0.001f &&
      fabsf(gaitProfile().settings.stanceWidthMm - 44.0f) < 0.001f &&
      fabsf(gaitProfile().settings.touchdownXMm + 24.0f) < 0.001f &&
      fabsf(gaitProfile().settings.maxForwardScale - 0.6f) < 0.001f;
  candidate.settings.strideMm = 121.0f;
  const bool outOfBoundsRejected = !validateGaitProfile(candidate) && !setGaitProfile(candidate);
  candidate = defaultGaitProfile();
  candidate.settings.cadenceHz = NAN;
  const bool nonFiniteRejected = !validateGaitProfile(candidate);
  const bool restored = setGaitProfile(original);
  if (!accepted || !outOfBoundsRejected || !nonFiniteRejected || !restored) {
    std::cerr << "FAIL: gait profile bounds or runtime activation failed\n";
  }
  return accepted && outOfBoundsRejected && nonFiniteRejected && restored;
}

bool validateMotionSmoothingBypass() {
  const MotionSmoothingSettings original = motionSmoothingSettings();
  MotionSmoothingSettings settings = defaultMotionSmoothingSettings();
  settings.enabled = false;
  const bool disabledAccepted = setMotionSmoothingSettings(settings) &&
      !motionSmoothingSettings().enabled;
  settings.schemaVersion = 1;
  const bool oldSchemaRejected = !validateMotionSmoothingSettings(settings);
  simSetTimeUs(0);
  rampFloat ramp;
  ramp.go(0.0f);
  simAdvanceTimeUs(20000);
  const float limited = commandWithMotionSmoothing(ramp, 16.0f, 180.0f, true);
  simAdvanceTimeUs(20000);
  const float direct = commandWithMotionSmoothing(ramp, 16.0f, 180.0f, false);
  simAdvanceTimeUs(20000);
  const float resumed = commandWithMotionSmoothing(ramp, 0.0f, 180.0f, true);
  const bool restored = setMotionSmoothingSettings(original);
  const bool passed = disabledAccepted && oldSchemaRejected && restored &&
      fabsf(limited - 3.6f) < 0.01f && fabsf(direct - 16.0f) < 0.01f &&
      fabsf(resumed - 12.4f) < 0.01f;
  if (!passed) std::cerr << "FAIL: smoothing switch bypass or restart behavior failed\n";
  return passed;
}

bool validateManualControlGuard() {
  ManualControlGuard guard;
  const bool granted = guard.grant("sil-authority-token", 1000, 100);
  const bool grantDoesNotMove = granted && guard.authorityActive() && !guard.snapshot().active;
  const bool wrongTokenRejected = !guard.acceptFrame(
      "wrong-token", 0, 120, LiveManualMode::Trot, 0.2f, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      DOMINO_MANUAL_TIMEOUT_MS);
  const bool frameAccepted = guard.acceptFrame(
      "sil-authority-token", 0, 120, LiveManualMode::Trot, 0.2f, 0.1f, -0.3f, 0.25f, -0.2f, 0.15f, -0.1f, 0.4f,
      DOMINO_MANUAL_TIMEOUT_MS);
  const bool replayRejected = !guard.acceptFrame(
      "sil-authority-token", 0, 130, LiveManualMode::Trot, 0.3f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      DOMINO_MANUAL_TIMEOUT_MS);
  const bool axisRejected = !guard.acceptFrame(
      "sil-authority-token", 1, 130, LiveManualMode::Trot, 1.01f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      DOMINO_MANUAL_TIMEOUT_MS);
  guard.tick(371, true);
  const bool timeoutNeutral = guard.authorityActive() && guard.snapshot().active &&
      !guard.snapshot().deadman && guard.snapshot().mode == LiveManualMode::Stand;
  const bool resumed = guard.acceptFrame(
      "sil-authority-token", 1, 400, LiveManualMode::Careful, -0.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -0.4f,
      DOMINO_MANUAL_TIMEOUT_MS);
  guard.tick(1100, true);
  const bool leaseRevoked = !guard.authorityActive() && !guard.snapshot().active;

  ManualControlGuard releaseGuard;
  const bool releaseValidated = releaseGuard.grant("release-token", 1000, 0) &&
      !releaseGuard.release("other-token") && releaseGuard.release("release-token") &&
      !releaseGuard.authorityActive();
  const bool passed = grantDoesNotMove && wrongTokenRejected && frameAccepted &&
      replayRejected && axisRejected && timeoutNeutral && resumed && leaseRevoked &&
      releaseValidated;
  if (!passed) std::cerr << "FAIL: manual-control authority or deadman guard failed\n";
  return passed;
}

bool validatePowerMonitorMath() {
  // TI INA226 datasheet example: 2 mOhm shunt, 1 mA current LSB,
  // bus register 9584, current register 10000, and power register 4792.
  const PowerMonitorScale scale = makeIna226Scale(0.002f, 32.768f);
  const bool exampleMatches = scale.valid && scale.calibration == 2560 &&
      fabsf(ina226BusVoltageV(9584) - 11.98f) < 0.001f &&
      fabsf(ina226CurrentA(10000, scale) - 10.0f) < 0.001f &&
      fabsf(ina226PowerW(4792, scale) - 119.8f) < 0.03f;
  const bool negativeCurrentWorks = ina226CurrentA(static_cast<uint16_t>(-500), scale) < 0.0f;
  const bool unsafeScaleRejected = !makeIna226Scale(0.0f, 30.0f).valid &&
      !makeIna226Scale(0.002f, NAN).valid;
  const bool dividerMatches =
      fabsf(dividerBatteryVoltageV(3168, 5.0f) - 15.84f) < 0.001f &&
      // 10 kOhm added across the module's 7.5 kOhm leg: 8:1.
      fabsf(dividerBatteryVoltageV(2100, 8.0f) - 16.80f) < 0.001f;
  if (!exampleMatches || !negativeCurrentWorks || !unsafeScaleRejected || !dividerMatches) {
    std::cerr << "FAIL: power-monitor calibration or register scaling failed\n";
  }
  return exampleMatches && negativeCurrentWorks && unsafeScaleRejected && dividerMatches;
}

bool validatePowerFaultGuard() {
  PowerFaultGuard guard(12.8f, 13.6f, 750);
  const bool transientIgnored = !guard.observe(100, true, true, 12.7f) &&
      !guard.observe(700, true, true, 12.6f) && !guard.latched();
  const bool recoveredWindowReset = !guard.observe(710, true, true, 13.0f) &&
      !guard.observe(800, true, true, 12.7f) && !guard.observe(1500, true, true, 12.6f);
  const bool sustainedTrip = guard.observe(1550, true, true, 12.5f) && guard.latched();
  const bool badRecoveryRejected = !guard.acknowledge(false, 14.0f) &&
      !guard.acknowledge(true, 13.59f) && guard.latched();
  const bool recovered = guard.acknowledge(true, 13.6f) && !guard.latched();
  PowerFaultGuard disarmedGuard(12.8f, 13.6f, 750);
  const bool disarmedCannotTrip = !disarmedGuard.observe(0, false, true, 10.0f) &&
      !disarmedGuard.observe(2000, false, true, 10.0f) && !disarmedGuard.latched();
  const bool passed = transientIgnored && recoveredWindowReset && sustainedTrip &&
      badRecoveryRejected && recovered && disarmedCannotTrip;
  if (!passed) std::cerr << "FAIL: low-voltage fault latch or recovery hysteresis failed\n";
  return passed;
}

bool validateCalibrationLease() {
  CalibrationLease lease;
  const bool inactive = !lease.expired(0) && !lease.expired(5000);
  lease.refresh(0);
  const bool initialWindow = !lease.expired(CalibrationLease::kTimeoutMs - 1) &&
      lease.expired(CalibrationLease::kTimeoutMs);
  lease.refresh(2500);
  const bool renewalRestartsWindow = !lease.expired(2500 + CalibrationLease::kTimeoutMs - 1) &&
      lease.expired(2500 + CalibrationLease::kTimeoutMs);
  lease.revoke();
  const bool revoked = !lease.expired(10000);

  CalibrationLease rolloverLease;
  rolloverLease.refresh(UINT32_MAX - 999U);
  const bool rolloverSafe = !rolloverLease.expired(999U) && rolloverLease.expired(1000U);
  const bool passed = inactive && initialWindow && renewalRestartsWindow && revoked && rolloverSafe;
  if (!passed) std::cerr << "FAIL: calibration lease timeout, renewal, revoke, or wraparound failed\n";
  return passed;
}

struct Options {
  uint32_t durationMs = kScenarioDurationMs;
  bool realtime = false;
  bool loopForever = false;
  std::string controlFile;
  std::string stateFile;
  std::string telemetryFile;
};

// Paces --realtime runs at one firmware step per kStepMs of wall-clock time.
#ifdef _WIN32
// A high-resolution waitable timer avoids Sleep(5) rounding up to the default
// ~15.6 ms Windows scheduler tick and slowing the whole robot down.
struct RealtimePacer {
  HANDLE timer;
  LARGE_INTEGER frequency;
  LONGLONG nextDeadline;
};

RealtimePacer createRealtimePacer(bool enabled) {
  if (!enabled) return RealtimePacer{NULL, LARGE_INTEGER(), 0};
  typedef HANDLE(WINAPI* CreateWaitableTimerExAFunction)(
      LPSECURITY_ATTRIBUTES, LPCSTR, DWORD, DWORD);
  HMODULE kernel32 = GetModuleHandleA("kernel32.dll");
  CreateWaitableTimerExAFunction createTimerEx =
      kernel32 == NULL
          ? NULL
          : reinterpret_cast<CreateWaitableTimerExAFunction>(
                GetProcAddress(kernel32, "CreateWaitableTimerExA"));
  HANDLE timer = createTimerEx == NULL
                     ? NULL
                     : createTimerEx(
                           NULL,
                           NULL,
                           CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                           TIMER_ALL_ACCESS);
  if (timer == NULL) {
    timer = CreateWaitableTimerA(NULL, FALSE, NULL);
  }
  LARGE_INTEGER frequency;
  LARGE_INTEGER now;
  QueryPerformanceFrequency(&frequency);
  QueryPerformanceCounter(&now);
  return {timer, frequency, now.QuadPart};
}

void waitRealtimeStep(RealtimePacer* pacer) {
  if (pacer == NULL || pacer->timer == NULL) {
    Sleep(kStepMs);
    return;
  }
  pacer->nextDeadline +=
      (pacer->frequency.QuadPart * static_cast<LONGLONG>(kStepMs)) / 1000LL;
  LARGE_INTEGER now;
  QueryPerformanceCounter(&now);
  const LONGLONG remainingTicks = pacer->nextDeadline - now.QuadPart;
  if (remainingTicks <= 0) {
    return;
  }
  LARGE_INTEGER dueTime;
  dueTime.QuadPart = -std::max<LONGLONG>(
      1,
      (remainingTicks * 10000000LL) / pacer->frequency.QuadPart);
  if (!SetWaitableTimer(pacer->timer, &dueTime, 0, NULL, NULL, FALSE)) {
    Sleep(kStepMs);
    return;
  }
  WaitForSingleObject(pacer->timer, INFINITE);
}

void closeRealtimePacer(RealtimePacer* pacer) {
  if (pacer != NULL && pacer->timer != NULL) CloseHandle(pacer->timer);
}
#else
// macOS / Linux: sleep until an absolute steady-clock deadline, so rounding in
// one step does not accumulate into drift.
struct RealtimePacer {
  bool enabled;
  std::chrono::steady_clock::time_point nextDeadline;
};

RealtimePacer createRealtimePacer(bool enabled) {
  return RealtimePacer{enabled, std::chrono::steady_clock::now()};
}

void waitRealtimeStep(RealtimePacer* pacer) {
  if (pacer == NULL || !pacer->enabled) {
    std::this_thread::sleep_for(std::chrono::milliseconds(kStepMs));
    return;
  }
  pacer->nextDeadline += std::chrono::milliseconds(kStepMs);
  const auto now = std::chrono::steady_clock::now();
  if (pacer->nextDeadline <= now) {
    // Fell behind (e.g. the machine was busy): resynchronise, don't race.
    if (now - pacer->nextDeadline > std::chrono::milliseconds(250)) pacer->nextDeadline = now;
    return;
  }
  std::this_thread::sleep_until(pacer->nextDeadline);
}

void closeRealtimePacer(RealtimePacer*) {}
#endif

uint8_t crc8DvbS2(const uint8_t* bytes, size_t length) {
  uint8_t crc = 0;
  for (size_t i = 0; i < length; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80U) ? static_cast<uint8_t>((crc << 1U) ^ 0xD5U)
                          : static_cast<uint8_t>(crc << 1U);
    }
  }
  return crc;
}

uint16_t microsecondsToCrsf(int microseconds) {
  const int clamped = std::max(1000, std::min(2000, microseconds));
  return static_cast<uint16_t>(172 + ((clamped - 1000) * 1639 + 500) / 1000);
}

std::vector<uint8_t> makeRcFrame(const int channelsUs[16]) {
  uint8_t payload[22] = {0};
  for (int channel = 0; channel < 16; ++channel) {
    const uint16_t raw = microsecondsToCrsf(channelsUs[channel]);
    const uint32_t bitStart = static_cast<uint32_t>(channel) * 11U;
    for (uint8_t bit = 0; bit < 11; ++bit) {
      if ((raw & (1U << bit)) != 0U) {
        const uint32_t destinationBit = bitStart + bit;
        payload[destinationBit >> 3U] |= static_cast<uint8_t>(1U << (destinationBit & 7U));
      }
    }
  }

  std::vector<uint8_t> frame;
  frame.reserve(26);
  frame.push_back(CRSF_ADDR_FC);
  frame.push_back(24);
  frame.push_back(CRSF_TYPE_RC_CHANNELS);
  frame.insert(frame.end(), payload, payload + 22);
  frame.push_back(crc8DvbS2(&frame[2], 23));
  return frame;
}

bool validateCrsfBurstRecovery() {
  initCrsfState();
  int channels[16];
  std::fill(channels, channels + 16, 1500);
  std::vector<uint8_t> damaged = makeRcFrame(channels);
  damaged.back() ^= 0x80;
  Serial2.inject(damaged);
  processCrsfFrames(90);
  const bool damagedRejected = crsfCrcErrorCount() == 1 && crsfAcceptedFrameCount() == 0 &&
      ch_us[0] == 1500 && !crsfLinkAlive(90);
  // A 64-frame burst (what queues up behind a ~1 s stall) is not worked through
  // a pass at a time: the old frames are dropped in bulk and the newest stick
  // position applies in the same pass. Old commands are never published.
  int staleChannels[16];
  std::fill(staleChannels, staleChannels + 16, 1500);
  staleChannels[0] = 1100;
  for (int index = 0; index < 60; ++index) Serial2.inject(makeRcFrame(staleChannels));
  channels[0] = 2000;
  for (int index = 0; index < 4; ++index) Serial2.inject(makeRcFrame(channels));
  processCrsfFrames(100);
  const bool firstPassBounded = crsfLastPassBytes() <= CRSF_RX_KEEP_NEWEST_BYTES &&
      crsfBacklogDropCount() == 1 && crsfBacklogDroppedBytes() > 1000 &&
      Serial2.available() == 0 && ch_us[0] > 1500 && crsfLinkAlive(100);
  const bool recovered = damagedRejected && crsfCrcErrorCount() == 1 &&
      crsfAcceptedFrameCount() > 0 && crsfAcceptedFrameCount() < 64 && crsfLinkAlive(140);
  // Fresh frames after the backlog should regain the current stick position.
  for (int index = 0; index < 8; ++index) Serial2.inject(makeRcFrame(channels));
  processCrsfFrames(145);
  const uint32_t burstBudgetHits = crsfReceiveBudgetHitCount();
  bool steadyStreamHealthy = true;
  for (int pass = 0; pass < 40; ++pass) {
    // Seven 26-byte frames approximate 250 Hz radio input in a 25 ms loop.
    for (int frame = 0; frame < 7; ++frame) Serial2.inject(makeRcFrame(channels));
    const unsigned long passNow = 170 + pass * 25;
    processCrsfFrames(passNow);
    steadyStreamHealthy &= crsfReceiveBudgetHitCount() == burstBudgetHits &&
        crsfPendingBytes() == 0 && crsfLinkAlive(passNow) && ch_us[0] > 1900;
  }
  const bool passed = firstPassBounded && recovered && steadyStreamHealthy &&
      !crsfLinkAlive(1145 + CRSF_TIMEOUT_MS);
  if (!passed) std::cerr << "FAIL: CRSF burst/CRC recovery or freshness check failed\n";
  initCrsfState();
  return passed;
}

bool validateCalibratedHipDirection() {
  using MoveLeg = void (*)(Adafruit_PWMServoDriver &, float, float, float);
  const MoveLeg movers[4] = {moveLegFL, moveLegFR, moveLegBL, moveLegBR};
  const uint8_t hips[4] = {0, 3, 14, 9};
  const float neutralY[4] = {38, -38, 38, -38};
  // The compiled default profile must already carry the installed hardware's
  // inverted left hips; patching them here previously hid that a reset or a
  // fallback to defaults dropped them and broke tilt.
  const ServoCalibrationProfile profile = defaultServoCalibrationProfile();
  for (const auto &joint : profile.joints) {
    const bool leftHip = joint.logicalChannel == 0 || joint.logicalChannel == 14;
    const bool rightHip = joint.logicalChannel == 3 || joint.logicalChannel == 9;
    if ((leftHip && joint.direction != -1) || (rightHip && joint.direction != 1)) {
      std::cerr << "FAIL: default profile does not invert exactly the left hips\n";
      return false;
    }
  }
  setServoCalibrationProfile(profile);
  Adafruit_PWMServoDriver driver;
  bool passed = true;
  for (int leg = 0; leg < 4; ++leg) {
    movers[leg](driver, -15.75f, neutralY[leg], 280.0f);
    const float neutral = commandedServoAnglesDeg()[hips[leg]];
    // Canonical outward-positive CAD hip motion maps through each active
    // calibration direction. Left channels are inverted for the installed
    // shafts; verify both directions using reachable CAD targets.
    movers[leg](driver, -15.75f, neutralY[leg] - 40.0f, 280.0f);
    const float inward = commandedServoAnglesDeg()[hips[leg]];
    passed = passed && inward < neutral - 5.0f;
    movers[leg](driver, -15.75f, neutralY[leg] + 40.0f, 280.0f);
    const float outward = commandedServoAnglesDeg()[hips[leg]];
    passed = passed && outward > neutral + 5.0f;

    // The production inverse has no fallback pose: an unreachable target
    // must hold the last valid command and count the IK failure.
    const uint32_t failuresBefore = legIkFailureCount();
    movers[leg](driver, 1000.0f, neutralY[leg], 280.0f);
    passed = passed && legIkFailureCount() == failuresBefore + 1 &&
        fabsf(commandedServoAnglesDeg()[hips[leg]] - outward) < 0.001f;
  }
  // The pure-kinematics scenarios below compare raw servo commands with the
  // CAD neutral pose, so they run on the CAD basis rather than the baseline.
  setServoCalibrationProfile(cadBasisProfile());
  if (!passed) std::cerr << "FAIL: calibrated CAD hip direction or invalid-target hold behavior failed\n";
  return passed;
}

bool validateServoWriteReuse() {
  Adafruit_PWMServoDriver driver;
  // The pure-kinematics scenarios below compare raw servo commands with the
  // CAD neutral pose, so they run on the CAD basis rather than the baseline.
  setServoCalibrationProfile(cadBasisProfile());
  setServoOutputsEnabled(driver, true);
  moveLegFR(driver, -15.75f, -38.0f, 280.0f);
  constexpr uint8_t kChannels[3] = {3, 4, 15};
  uint32_t firstWrites[3] = {};
  for (int index = 0; index < 3; ++index) {
    firstWrites[index] = simServoWriteCount(kChannels[index]);
  }

  moveLegFR(driver, -15.75f, -38.0f, 280.0f);
  bool passed = true;
  for (int index = 0; index < 3; ++index) {
    passed = passed && simServoWriteCount(kChannels[index]) == firstWrites[index];
  }

  simAdvanceTimeUs(250000);
  moveLegFR(driver, -15.75f, -38.0f, 280.0f);
  for (int index = 0; index < 3; ++index) {
    passed = passed && simServoWriteCount(kChannels[index]) == firstWrites[index] + 1;
  }

  setServoOutputsEnabled(driver, false);
  setServoOutputsEnabled(driver, true);
  moveLegFR(driver, -15.75f, -38.0f, 280.0f);
  for (int index = 0; index < 3; ++index) {
    passed = passed && simServoWriteCount(kChannels[index]) == firstWrites[index] + 2;
  }
  setServoOutputsEnabled(driver, false);
  if (!passed) std::cerr << "FAIL: unchanged PCA writes or re-enable refresh\n";
  return passed;
}

bool applyScenario(uint32_t scenarioMs, int channelsUs[16]) {
  for (int channel = 0; channel < 16; ++channel) {
    channelsUs[channel] = 1500;
  }

  channelsUs[SA_CH_INDEX] = 1000;
  channelsUs[kRideHeightChannelIndex] = 2000;
  channelsUs[5] = 1000;  // SB up: no learned policy, so the gait/tilt checks run on the built-in gait.
  channelsUs[SC_CH_INDEX] = 1000;
  channelsUs[7] = 1000;

  if (scenarioMs < 500U || scenarioMs >= kLinkDropMs) {
    return false;
  }

  if (scenarioMs >= 1500U) {
    channelsUs[SA_CH_INDEX] = 2000;
  }

  if (scenarioMs >= 4500U && scenarioMs < 6000U) {
    channelsUs[7] = 2000;
    channelsUs[SC_CH_INDEX] = 2000;  // Gait request must remain blocked by SD/tilt.
    if (scenarioMs < 4700U) {
      // Deliberately hold the sticks while switching. The mode-input
      // interlock must suppress this command until a centred handoff occurs.
      channelsUs[0] = 1900;
      channelsUs[1] = 1800;
      channelsUs[3] = 1750;
    } else if (scenarioMs < 5300U) {
      // Keep all motion axes centred through the debounced TILT transition and
      // its 120 ms handoff interlock.
    } else if (scenarioMs < 5600U) {
      // Hold an isolated full positive roll long enough to verify that the
      // fixed-foot inverse moves the shoulder joints and lateral leg targets.
      // A Z-only approximation can still tilt the proxy, but it makes the real
      // chassis arc around the support plane and must fail this regression.
      channelsUs[0] = 2000;
    } else if (scenarioMs < 5900U) {
      channelsUs[0] = 1000;
    } else {
      const float phase = static_cast<float>(scenarioMs - 5900U) * 0.0062831853f / 1000.0f;
      channelsUs[0] = 1500 + static_cast<int>(430.0f * sinf(phase));
      channelsUs[1] = 1500 + static_cast<int>(250.0f * cosf(phase * 0.7f));
      channelsUs[3] = 1500 + static_cast<int>(320.0f * sinf(phase * 0.5f));
    }
  }

  // Leaving tilt hands off to stand through a slow neutral transition; the
  // careful crawl is requested straight away and starts once it completes.
  if (scenarioMs >= 6000U && scenarioMs < kTrotRequestMs) {
    channelsUs[SC_CH_INDEX] = 1500;
    channelsUs[7] = 1000;
    if (scenarioMs >= kCarefulMotionMs) {
      channelsUs[3] = 1600;
      channelsUs[1] = 1900;
    }
  }

  // Changing from the careful crawl to the trot needs a different foot
  // schedule, so the firmware lands the feet and hands off through a neutral
  // pose with the sticks centred. The published mode is TRANSITION until that
  // finishes, so the sticks stay centred until the handoff is complete.
  if (scenarioMs >= kTrotRequestMs && scenarioMs < kLinkDropMs) {
    channelsUs[SC_CH_INDEX] = 2000;
    channelsUs[7] = 1000;
    if (scenarioMs >= kTrotMotionMs) {
      channelsUs[3] = 1680;  // Yaw / right-stick horizontal: gentle turn.
      channelsUs[1] = 1900;  // Right-stick vertical: forward travel.
    }
  }

  if (scenarioMs >= kTrotMotionMs && scenarioMs < kLinkDropMs) {
    const uint32_t heightProgressMs = scenarioMs - kTrotMotionMs;
    channelsUs[kRideHeightChannelIndex] = 2000 -
        static_cast<int>((1000U * heightProgressMs) / (kLinkDropMs - kTrotMotionMs));
  }
  return true;
}

bool readControlFile(const std::string& path, int channelsUs[16]) {
  std::ifstream stream(path.c_str());
  if (!stream) {
    return false;
  }

  for (int channel = 0; channel < 16; ++channel) {
    int value = 1500;
    if (!(stream >> value)) {
      return false;
    }
    channelsUs[channel] = std::max(1000, std::min(2000, value));
  }
  return true;
}

const char* modeName(int mode) {
  switch (mode) {
    case 0:
      return "STOW";
    case 1:
      return "STAND";
    case 2:
      return "TILT";
    case 3:
      return "BALANCE";
    case 4:
      return "GAIT";
    case 5:
      return "CAREFUL";
    default:
      return "UNKNOWN";
  }
}

std::string makeStateJson(uint32_t elapsedMs, uint32_t scenarioMs) {
  std::ostringstream output;
  output << std::fixed << std::setprecision(2);
  output << "{\"elapsed_ms\":" << elapsedMs;
  output << ",\"scenario_ms\":" << scenarioMs;
  output << ",\"mode\":\"" << modeName(dominoSilBodyMode()) << "\"";
  output << ",\"link_alive\":" << (crsfLinkAlive(millis()) ? "true" : "false");
  output << ",\"tilt_active\":" << (dominoSilTiltActive() ? "true" : "false");
  output << ",\"gait_active\":" << (dominoSilGaitActive() ? "true" : "false");
  output << ",\"motion_input_armed\":"
         << (dominoSilMotionInputArmed() ? "true" : "false");
  output << ",\"gait_phase_rad\":" << dominoSilGaitPhaseRad();
  output << ",\"gait_command\":["
         << dominoSilGaitForwardCommand() << ','
         << dominoSilGaitTurnCommand() << ']';
  output << ",\"ride_height_mm\":" << dominoSilRideHeightMm();
  output << ",\"accepted_frames\":" << crsfAcceptedFrameCount();
  output << ",\"target_z_mm\":" << dominoSilTargetZ();
  output << ",\"pose_z_mm\":" << dominoSilPoseZ();
  output << ",\"leg_command_xyz_mm\":[";
  for (int leg = 0; leg < 4; ++leg) {
    if (leg != 0) {
      output << ',';
    }
    output << '['
           << dominoSilLegCommandX(leg) << ','
           << dominoSilLegCommandY(leg) << ','
           << dominoSilLegCommandZ(leg) << ']';
  }
  output << ']';
  output << ",\"body_pose_rpy_deg\":["
         << dominoSilBodyRollDeg() << ','
         << dominoSilBodyPitchDeg() << ','
         << dominoSilBodyYawDeg() << ']';

  output << ",\"channels_us\":[";
  for (int channel = 0; channel < 16; ++channel) {
    if (channel != 0) {
      output << ',';
    }
    output << ch_us[channel];
  }
  output << ']';

  output << ",\"servo_angle_deg\":[";
  for (int channel = 0; channel < 16; ++channel) {
    if (channel != 0) {
      output << ',';
    }
    output << simServoAngleDeg(static_cast<uint8_t>(channel));
  }
  output << ']';

  output << ",\"servo_pulse_us\":[";
  for (int channel = 0; channel < 16; ++channel) {
    if (channel != 0) {
      output << ',';
    }
    output << simServoPulseUs(static_cast<uint8_t>(channel));
  }
  output << "]}";
  return output.str();
}

bool writeTextFile(const std::string& path, const std::string& content, bool append) {
  if (path.empty()) {
    return true;
  }

  std::ofstream stream(
      path.c_str(),
      append ? (std::ios::out | std::ios::app) : std::ios::out);
  if (!stream) {
    std::cerr << "Unable to write " << path << "\n";
    return false;
  }
  stream << content << '\n';
  stream.close();
  return true;
}

bool writeStateSnapshot(
    const std::string& path,
    const std::string& content,
    uint64_t sequence) {
  // MoveFileEx can stall indefinitely when Windows filesystem filters inspect
  // a destination that Node is polling. Alternate two independently-written
  // slots instead. Readers parse both and retain the newest complete frame;
  // if they catch one slot mid-write, the other remains valid.
  const std::string slotPath = path + "." + ((sequence & 1ULL) == 0 ? "0" : "1");
  return writeTextFile(slotPath, content, false);
}

Options parseOptions(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument == "--realtime") {
      options.realtime = true;
    } else if (argument == "--loop") {
      options.loopForever = true;
    } else if (argument == "--duration-ms" && index + 1 < argc) {
      options.durationMs = static_cast<uint32_t>(strtoul(argv[++index], NULL, 10));
    } else if (argument == "--control-file" && index + 1 < argc) {
      options.controlFile = argv[++index];
    } else if (argument == "--state-file" && index + 1 < argc) {
      options.stateFile = argv[++index];
    } else if (argument == "--telemetry-file" && index + 1 < argc) {
      options.telemetryFile = argv[++index];
    }
  }
  return options;
}

bool validateOutputs(bool sawStand, bool sawTilt, bool sawGait, bool sawCareful,
                     bool gaitTiltInterlockViolation,
                     bool motionInputInterlockViolation,
                     bool sawPositiveFixedFootRoll,
                     bool sawNegativeFixedFootRoll,
                     bool fixedFootRollViolation,
                     bool gaitHeightTransitionDropout,
                     bool gaitSupportViolation,
                     bool sawGaitSwing,
                     bool sawGaitSupportOverlap,
                     bool carefulSupportViolation,
                     bool sawCarefulSwing,
                     float gaitMinX, float gaitMaxX, float gaitMaxLiftMm,
                     bool sawFailsafeStow,
                     float minRideHeightMm, float maxRideHeightMm,
                     const float minAngle[16], const float maxAngle[16]) {
  bool passed = true;
  for (size_t index = 0; index < sizeof(kServoChannels); ++index) {
    const uint8_t channel = kServoChannels[index];
    const uint16_t pulse = simServoPulseUs(channel);
    if (simServoWriteCount(channel) == 0 || pulse < 500U || pulse > 2500U ||
        !std::isfinite(simServoAngleDeg(channel))) {
      std::cerr << "FAIL: invalid output on servo channel " << static_cast<int>(channel) << "\n";
      passed = false;
    }
  }
  if (!sawStand) {
    std::cerr << "FAIL: stand mode was never reached\n";
    passed = false;
  }
  if (!sawTilt) {
    std::cerr << "FAIL: tilt mode was never reached\n";
    passed = false;
  }
  if (!sawGait) {
    std::cerr << "FAIL: gait mode was never reached\n";
    passed = false;
  }
  if (!sawCareful) {
    std::cerr << "FAIL: careful walk mode was never reached\n";
    passed = false;
  }
  if (gaitTiltInterlockViolation) {
    std::cerr << "FAIL: gait ran while the SD tilt request was active\n";
    passed = false;
  }
  if (motionInputInterlockViolation) {
    std::cerr << "FAIL: held sticks actuated the newly selected motion mode before centering\n";
    passed = false;
  }
  if (!sawPositiveFixedFootRoll || !sawNegativeFixedFootRoll || fixedFootRollViolation) {
    std::cerr << "FAIL: isolated +/- roll did not preserve the fixed-world-foot body transform\n";
    passed = false;
  }
  if (gaitHeightTransitionDropout) {
    std::cerr << "FAIL: gait dropped out while ride height changed\n";
    passed = false;
  }
  if (gaitSupportViolation || !sawGaitSwing || !sawGaitSupportOverlap) {
    std::cerr << "FAIL: gait did not preserve two-foot swing and four-foot transition support"
              << " (violation=" << gaitSupportViolation << " twoFootSwing=" << sawGaitSwing
              << " fourFootOverlap=" << sawGaitSupportOverlap << ")\n";
    passed = false;
  }
  if (carefulSupportViolation || !sawCarefulSwing) {
    std::cerr << "FAIL: careful walk did not preserve at least three planted feet\n";
    passed = false;
  }
  if ((gaitMaxX - gaitMinX) < 15.0f || gaitMaxLiftMm < 8.0f) {
    std::cerr << "FAIL: gait scenario did not produce enough stride and foot lift\n";
    passed = false;
  }
  if (!sawFailsafeStow) {
    std::cerr << "FAIL: link-loss failsafe did not return to stow\n";
    passed = false;
  }
  if ((maxRideHeightMm - minRideHeightMm) < 40.0f) {
    std::cerr << "FAIL: continuous ride-height scenario did not traverse the validated range\n";
    passed = false;
  }

  float maximumTravel = 0.0f;
  for (size_t index = 0; index < sizeof(kServoChannels); ++index) {
    const uint8_t channel = kServoChannels[index];
    maximumTravel = std::max(maximumTravel, maxAngle[channel] - minAngle[channel]);
  }
  if (maximumTravel < 5.0f) {
    std::cerr << "FAIL: tilt scenario did not move the simulated servos\n";
    passed = false;
  }

  // Deep stow changes only the sagittal linkage drives. The shoulder pulses
  // must return to their calibrated, straight high-stand references rather
  // than acquiring a height-dependent right-side abduction angle.
  constexpr uint8_t kHipChannels[4] = {0, 3, 14, 9};
  constexpr float kExpectedStraightHipDeg[4] = {129.87f, 105.44f, 119.88f, 115.42f};
  for (size_t index = 0; index < 4; ++index) {
    const float angle = simServoAngleDeg(kHipChannels[index]);
    if (fabsf(angle - kExpectedStraightHipDeg[index]) > 0.35f) {
      std::cerr << "FAIL: stow shoulder channel "
                << static_cast<int>(kHipChannels[index])
                << " drifted to " << angle << " degrees\n";
      passed = false;
    }
  }
  return passed;
}
}  // namespace

int main(int argc, char** argv) {
  const Options options = parseOptions(argc, argv);
  RealtimePacer realtimePacer = createRealtimePacer(options.realtime);
  const bool calibrationMathPassed = validateCalibrationMath();
  const bool gaitProfilesPassed = validateGaitProfiles();
  const bool smoothingBypassPassed = validateMotionSmoothingBypass();
  const bool manualControlPassed = validateManualControlGuard();
  const bool powerMonitorMathPassed = validatePowerMonitorMath();
  const bool powerFaultGuardPassed = validatePowerFaultGuard();
  const bool calibrationLeasePassed = validateCalibrationLease();
  const bool crsfBurstPassed = validateCrsfBurstRecovery();
  const bool fallbackHipDirectionPassed = validateCalibratedHipDirection();
  const bool servoWriteReusePassed = validateServoWriteReuse();
  simSetTimeUs(0);
  simResetServoOutputs();
  setup();

  float minAngle[16];
  float maxAngle[16];
  for (int channel = 0; channel < 16; ++channel) {
    minAngle[channel] = 10000.0f;
    maxAngle[channel] = -10000.0f;
  }

  bool sawStand = false;
  bool sawTilt = false;
  bool sawGait = false;
  bool sawCareful = false;
  bool gaitTiltInterlockViolation = false;
  bool motionInputInterlockViolation = false;
  bool sawPositiveFixedFootRoll = false;
  bool sawNegativeFixedFootRoll = false;
  bool fixedFootRollViolation = false;
  bool gaitHeightTransitionStarted = false;
  bool gaitHeightTransitionDropout = false;
  bool gaitSupportViolation = false;
  bool sawGaitSwing = false;
  bool sawGaitSupportOverlap = false;
  bool carefulSupportViolation = false;
  bool sawCarefulSwing = false;
  bool sawFailsafeStow = false;
#if DOMINO_SERVO_RELAY_ENABLED
  bool sawServoPower = false;
  bool servoPowerViolation = false;
#endif
  bool tiltSlewViolation = false;
  bool tiltRollSampleValid = false;
  float lastTiltRollDeg = 0.0f;
  uint32_t lastTiltRollChangeMs = 0;
  float gaitMinX = 10000.0f;
  float gaitMaxX = -10000.0f;
  float gaitMaxLiftMm = 0.0f;
  float minRideHeightMm = 10000.0f;
  float maxRideHeightMm = -10000.0f;
  uint32_t nextFrameMs = 0;
  uint32_t nextTelemetryMs = 0;
  uint64_t statePublishSequence = 0;
  uint32_t elapsedMs = millis();

  while (options.loopForever || elapsedMs <= options.durationMs) {
    const uint32_t scenarioMs = elapsedMs % kLoopPeriodMs;
    int channelsUs[16];
    const bool interactiveControl = !options.controlFile.empty();
    const bool linkEnabled = interactiveControl
                                 ? readControlFile(options.controlFile, channelsUs)
                                 : applyScenario(scenarioMs, channelsUs);

    if (!interactiveControl && scenarioMs < kStepMs) {
      nextFrameMs = elapsedMs;
    }
    if (linkEnabled && elapsedMs >= nextFrameMs) {
      Serial2.inject(makeRcFrame(channelsUs));
      nextFrameMs = elapsedMs + kFrameIntervalMs;
    }

    loop();
    const int mode = dominoSilBodyMode();
#if DOMINO_SERVO_RELAY_ENABLED
    // Power needs SA high (scenario: 1.5 s), and the robot may leave the stow
    // pose only while it is on.
    sawServoPower = sawServoPower || dominoSilServoPowerOn();
    if (dominoSilServoPowerOn() ? (!interactiveControl && elapsedMs < 1500U) : mode != 0) {
      servoPowerViolation = true;
    }
#endif
    if (mode == 2) {
      const float rollDeg = dominoSilBodyRollDeg();
      if (tiltRollSampleValid && fabsf(rollDeg - lastTiltRollDeg) > 0.001f) {
        const float maximumChange = 180.0f *
            static_cast<float>(elapsedMs - lastTiltRollChangeMs) / 1000.0f + 0.05f;
        tiltSlewViolation = tiltSlewViolation ||
            fabsf(rollDeg - lastTiltRollDeg) > maximumChange;
        lastTiltRollChangeMs = elapsedMs;
      }
      if (!tiltRollSampleValid) lastTiltRollChangeMs = elapsedMs;
      lastTiltRollDeg = rollDeg;
      tiltRollSampleValid = true;
    } else {
      tiltRollSampleValid = false;
    }
    sawStand = sawStand || mode == 1;
    sawTilt = sawTilt || mode == 2;
    sawGait = sawGait || mode == 4;
    sawCareful = sawCareful || mode == 5;
    gaitTiltInterlockViolation =
        gaitTiltInterlockViolation || ((mode == 4 || mode == 5) && ch_us[7] > 1600);
    if (!dominoSilMotionInputArmed()) {
      motionInputInterlockViolation = motionInputInterlockViolation ||
          fabsf(dominoSilGaitForwardCommand()) > 0.01f ||
          fabsf(dominoSilGaitTurnCommand()) > 0.01f ||
          fabsf(dominoSilBodyRollDeg()) > 0.1f ||
          fabsf(dominoSilBodyPitchDeg()) > 0.1f ||
          fabsf(dominoSilBodyYawDeg()) > 0.1f;
    }
    if (mode == 2 && dominoSilMotionInputArmed() &&
        fabsf(dominoSilBodyRollDeg()) > 19.0f &&
        fabsf(dominoSilBodyPitchDeg()) < 0.1f &&
        fabsf(dominoSilBodyYawDeg()) < 0.1f) {
      const bool positiveRoll = dominoSilBodyRollDeg() > 0.0f;
      sawPositiveFixedFootRoll = sawPositiveFixedFootRoll || positiveRoll;
      sawNegativeFixedFootRoll = sawNegativeFixedFootRoll || !positiveRoll;
      constexpr float kNeutralLegY[4] = {38.0f, -38.0f, 38.0f, -38.0f};
      constexpr uint8_t kHipChannels[4] = {0, 3, 14, 9};
      constexpr float kNeutralHipDeg[4] = {129.87f, 105.44f, 119.88f, 115.42f};
      for (int leg = 0; leg < 4; ++leg) {
        const bool left = leg == 0 || leg == 2;
        const bool extended = positiveRoll ? left : !left;
        const float x = dominoSilLegCommandX(leg);
        const float y = dominoSilLegCommandY(leg);
        const float z = dominoSilLegCommandZ(leg);
        fixedFootRollViolation = fixedFootRollViolation ||
            fabsf(x + 15.75f) > 1.0f ||
            fabsf(y - kNeutralLegY[leg]) < 70.0f ||
            (extended ? z < 290.0f : z > 240.0f) ||
            // This scenario uses default canonical directions. The physical
            // left-inverted profile is checked separately above.
            (left ? 1.0f : -1.0f) * (positiveRoll ? 1.0f : -1.0f) *
                (simServoAngleDeg(kHipChannels[leg]) - kNeutralHipDeg[leg]) < 10.0f;
      }
    }
    if (!interactiveControl && scenarioMs >= kTrotMotionMs && scenarioMs < kLinkDropMs) {
      gaitHeightTransitionStarted = gaitHeightTransitionStarted || mode == 4;
      if (gaitHeightTransitionStarted) {
        gaitHeightTransitionDropout = gaitHeightTransitionDropout || mode != 4;
      }
    }
    sawFailsafeStow = sawFailsafeStow || (elapsedMs > kLinkDropMs + 1000U && mode == 0);
    const float rideHeightMm = dominoSilRideHeightMm();
    minRideHeightMm = std::min(minRideHeightMm, rideHeightMm);
    maxRideHeightMm = std::max(maxRideHeightMm, rideHeightMm);

    if (mode == 4 && dominoSilMotionInputArmed()) {
      int stanceLegCount = 0;
      for (int leg = 0; leg < 4; ++leg) {
        const float x = dominoSilLegCommandX(leg);
        const float z = dominoSilLegCommandZ(leg);
        gaitMinX = std::min(gaitMinX, x);
        gaitMaxX = std::max(gaitMaxX, x);
        const float liftMm = dominoSilPoseZ() - z;
        gaitMaxLiftMm = std::max(gaitMaxLiftMm, liftMm);
        if (liftMm <= 0.75f) {
          ++stanceLegCount;
        }
      }
      gaitSupportViolation = gaitSupportViolation || stanceLegCount < 2;
      sawGaitSwing = sawGaitSwing || stanceLegCount == 2;
      sawGaitSupportOverlap = sawGaitSupportOverlap || stanceLegCount == 4;
    }

    if (mode == 5 && dominoSilMotionInputArmed()) {
      int stanceLegCount = 0;
      for (int leg = 0; leg < 4; ++leg) {
        const float liftMm = dominoSilPoseZ() - dominoSilLegCommandZ(leg);
        if (liftMm <= 0.75f) {
          ++stanceLegCount;
        }
      }
      carefulSupportViolation = carefulSupportViolation || stanceLegCount < 3;
      sawCarefulSwing = sawCarefulSwing || stanceLegCount == 3;
    }

    for (size_t index = 0; index < sizeof(kServoChannels); ++index) {
      const uint8_t channel = kServoChannels[index];
      const float angle = simServoAngleDeg(channel);
      minAngle[channel] = std::min(minAngle[channel], angle);
      maxAngle[channel] = std::max(maxAngle[channel], angle);
    }

    if (elapsedMs >= nextTelemetryMs) {
      const std::string state = makeStateJson(elapsedMs, scenarioMs);
      if (!options.stateFile.empty()) {
        writeStateSnapshot(options.stateFile, state, statePublishSequence++);
      }
      if (!options.telemetryFile.empty()) {
        writeTextFile(options.telemetryFile, state, true);
      }
      nextTelemetryMs = elapsedMs + kTelemetryIntervalMs;
    }

    simAdvanceTimeUs(static_cast<uint64_t>(kStepMs) * 1000ULL);
    if (options.realtime) {
      waitRealtimeStep(&realtimePacer);
    }
    elapsedMs = millis();
  }

  if (options.loopForever) {
    return 0;
  }

#if DOMINO_SERVO_RELAY_ENABLED
  const bool servoPowerPassed = sawServoPower && !servoPowerViolation && !dominoSilServoPowerOn();
  if (!servoPowerPassed) {
    std::cerr << "FAIL: servo power (seen=" << sawServoPower << " violation="
              << servoPowerViolation << " still on at end=" << dominoSilServoPowerOn() << ")\n";
  }
#else
  constexpr bool servoPowerPassed = true;
#endif
  if (tiltSlewViolation) std::cerr << "FAIL: tilt roll exceeded its commanded slew rate\n";
  const bool passed = calibrationMathPassed && gaitProfilesPassed && smoothingBypassPassed &&
      manualControlPassed &&
      powerMonitorMathPassed && powerFaultGuardPassed && calibrationLeasePassed && crsfBurstPassed && fallbackHipDirectionPassed &&
      servoWriteReusePassed && servoPowerPassed && !tiltSlewViolation &&
      validateOutputs(sawStand, sawTilt, sawGait, sawCareful,
                                      gaitTiltInterlockViolation,
                                      motionInputInterlockViolation,
                                      sawPositiveFixedFootRoll,
                                      sawNegativeFixedFootRoll,
                                      fixedFootRollViolation,
                                      gaitHeightTransitionDropout,
                                      gaitSupportViolation,
                                      sawGaitSwing,
                                      sawGaitSupportOverlap,
                                      carefulSupportViolation,
                                      sawCarefulSwing,
                                      gaitMinX, gaitMaxX, gaitMaxLiftMm,
                                      sawFailsafeStow,
                                      minRideHeightMm, maxRideHeightMm,
                                      minAngle, maxAngle);
  std::cout << "SIL " << (passed ? "PASS" : "FAIL")
            << ": frames=" << crsfAcceptedFrameCount()
            << " final_mode=" << modeName(dominoSilBodyMode())
            << " final_pose_z_mm=" << dominoSilPoseZ() << "\n";
  closeRealtimePacer(&realtimePacer);
  return passed ? 0 : 1;
}
