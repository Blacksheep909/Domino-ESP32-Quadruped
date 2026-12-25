// Host tests for the pure logic of the Domino PCB firmware. Run with run.ps1.
#include <math.h>
#include <stdio.h>

#include "acs712_math.h"
#include "board_pins.h"
#include "imu_mount.h"
#include "power_monitor_math.h"
#include "servo_relay_guard.h"
#include "status_light.h"

static int failures = 0;
#define CHECK(condition)                                        \
  do {                                                          \
    if (!(condition)) {                                         \
      ++failures;                                               \
      printf("FAIL line %d: %s\n", __LINE__, #condition);       \
    }                                                           \
  } while (0)

static bool near(float a, float b, float tolerance) { return fabsf(a - b) <= tolerance; }

using State = ServoRelayGuard::State;

// Drives the guard in 10 ms steps like the control loop.
struct Bench {
  ServoRelayGuard guard;
  ServoRelayInputs in;
  uint32_t now;
  explicit Bench(uint32_t start = 0) : now(start) {
    in.linkFresh = true;
    in.failsafe = false;
    in.stowed = true;
  }
  bool run(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 10) {
      now += 10;
      guard.update(now, in);
    }
    return guard.powered();
  }
  void arm() {
    in.saUs = 1000;
    run(300);
    in.saUs = 2000;
    run(1000);
    in.stowed = false;  // the robot stands up
  }
};

static void testRelayRadio() {
  {
    Bench b;
    b.in.saUs = 2000;  // switched on with SA already up
    CHECK(!b.run(5000));
    b.in.saUs = 1500;
    CHECK(!b.run(1000));
    b.in.saUs = 2000;
    CHECK(!b.run(1000));
    b.in.saUs = 1000;
    CHECK(!b.run(100));  // too short to count as low
    b.in.saUs = 2000;
    CHECK(!b.run(1000));
    b.in.saUs = 1000;
    CHECK(!b.run(300));
    b.in.saUs = 2000;
    b.in.stowed = false;
    CHECK(!b.run(1000));
    b.in.stowed = true;
    CHECK(!b.run(140));
    CHECK(b.run(30));
    CHECK(!b.guard.motionAllowed(b.now));  // contact closing, legs reaching stow
    b.run(400);
    CHECK(!b.guard.motionAllowed(b.now));
    b.run(120);
    CHECK(b.guard.motionAllowed(b.now));
  }
  {  // SA low: lie down first, then off; a new low-high is needed.
    Bench b;
    b.arm();
    CHECK(b.guard.motionAllowed(b.now));
    b.in.saUs = 1000;
    CHECK(b.run(100));
    CHECK(b.guard.motionAllowed(b.now));  // glitch filter
    CHECK(b.run(3000));
    CHECK(b.guard.state() == State::Lowering && !b.guard.motionAllowed(b.now));
    b.in.stowed = true;
    CHECK(b.run(400));
    CHECK(!b.run(400));
    b.in.saUs = 2000;
    CHECK(b.run(1000));  // SA was held low, so raising it arms again
  }
  {  // SA raised again while lying down: carries on.
    Bench b;
    b.arm();
    b.in.saUs = 1000;
    b.run(1000);
    b.in.saUs = 2000;
    CHECK(b.run(50) && b.guard.motionAllowed(b.now));
  }
  {  // Stow never reached: power still goes off.
    Bench b;
    b.arm();
    b.in.saUs = 1000;
    CHECK(b.run(9000));
    CHECK(!b.run(1500));
  }
}

static void testRelayLinkLoss() {
  Bench b;
  b.arm();
  b.in.linkFresh = false;  // short dropout: a standing robot is not dropped
  CHECK(b.run(900) && b.guard.motionAllowed(b.now));
  b.in.failsafe = true;
  CHECK(b.run(2000));
  CHECK(!b.guard.motionAllowed(b.now));
  b.in.failsafe = false;  // link back with SA still high: finish and stay off
  b.in.linkFresh = true;
  CHECK(b.run(500));
  CHECK(!b.guard.motionAllowed(b.now));
  b.in.stowed = true;
  CHECK(!b.run(600));
  CHECK(!b.run(5000));
  b.in.saUs = 1000;
  b.run(300);
  b.in.saUs = 2000;
  CHECK(b.run(300));

  Bench c;  // a link gap between SA low and SA high restarts the sequence
  c.in.saUs = 1000;
  c.run(300);
  c.in.linkFresh = false;
  c.run(50);
  c.in.linkFresh = true;
  c.in.saUs = 2000;
  CHECK(!c.run(1000));
}

static void testRelayHardStopAndCalibration() {
  Bench b;
  b.arm();
  b.in.hardStop = true;
  b.now += 1;
  CHECK(!b.guard.update(b.now, b.in));  // same pass
  b.in.hardStop = false;
  b.in.stowed = true;
  CHECK(!b.run(3000));  // SA still high

  Bench c;  // calibration: no radio, no SA
  c.in.linkFresh = false;
  c.in.failsafe = true;
  c.in.stowed = false;
  c.in.calibration = true;
  CHECK(c.run(10));
  CHECK(c.guard.state() == State::Calibration && !c.guard.motionAllowed(c.now));
  c.in.hardStop = true;
  c.now += 1;
  CHECK(!c.guard.update(c.now, c.in));
  c.in.hardStop = false;
  CHECK(!c.run(200));  // minimum off time
  CHECK(c.run(200));
  c.in.calibration = false;  // exit, lost cable or expired lease
  c.now += 1;
  CHECK(!c.guard.update(c.now, c.in));

  Bench d;  // from driving into calibration: off, pause, on
  d.arm();
  d.in.calibration = true;
  d.now += 1;
  CHECK(!d.guard.update(d.now, d.in));
  CHECK(!d.run(280));
  CHECK(d.run(40));
  d.in.calibration = false;
  d.in.stowed = true;
  CHECK(!d.run(3000));  // SA is still high: calibration never arms driving
}

static void testRelayStudioDrive() {
  Bench b;
  b.in.saUs = 1000;
  CHECK(!b.run(1000));
  b.in.studioDrive = true;
  CHECK(b.run(200));
  b.in.stowed = false;
  CHECK(b.run(3000) && b.guard.motionAllowed(b.now));
  b.in.studioDrive = false;  // released with SA low: lie down, off
  CHECK(b.run(1000) && !b.guard.motionAllowed(b.now));
  b.in.stowed = true;
  CHECK(!b.run(600));
}

static void testRelayClockWrap() {
  Bench b(0xffffff00u);
  b.arm();
  CHECK(b.guard.powered() && b.guard.motionAllowed(b.now));
}

static void testCurrent() {
  const float zero = DOMINO_CURRENT_ZERO_MV;
  const float scale = DOMINO_CURRENT_MICROVOLT_PER_AMP / 1000.0f;
  CHECK(near(zero, 2500.0f * 5.1f / 11.9f, 1.0f));
  CHECK(near(scale, 66.0f * 5.1f / 11.9f, 0.01f));
  CHECK(DOMINO_CURRENT_SIGN == -1);
  CHECK(near(acs712CurrentA(zero - 282.86f, zero, scale, -1, 1.0f), 10.0f, 0.01f));
  CHECK(near(acs712CurrentA(zero + 28.286f, zero, scale, -1, 1.0f), -1.0f, 0.01f));
  CHECK(near(acs712CurrentA(zero + 282.86f, zero, scale, 1, 1.0f), 10.0f, 0.01f));
  CHECK(near(acs712CurrentA(zero - 282.86f, zero, scale, -1, 1.05f), 10.5f, 0.01f));
  // The full 30 A range stays inside the ESP32's calibrated input range.
  CHECK(zero - 30.0f * scale > 150.0f && zero + 30.0f * scale < 2300.0f);
  CHECK(isnan(acs712CurrentA(0.0f, zero, scale, -1, 1.0f)));
  CHECK(isnan(acs712CurrentA(3100.0f, zero, scale, -1, 1.0f)));
  CHECK(isnan(acs712CurrentA(zero, zero, 0.0f, -1, 1.0f)));

  Acs712Zero good(1071.0f, 100.0f);
  for (int i = 0; i < 12; ++i) good.update(1050.0f + (i % 2), false);
  CHECK(!good.valid());
  good.update(1050.0f, false);
  CHECK(good.valid() && near(good.zeroMv(), 1050.5f, 0.6f));
  for (int i = 0; i < 50; ++i) good.update(900.0f, false);
  CHECK(near(good.zeroMv(), 1050.5f, 0.6f));  // taken once

  Acs712Zero missing(1071.0f, 100.0f);
  for (int i = 0; i < 100; ++i) missing.update(0.0f, false);
  CHECK(!missing.valid());
  Acs712Zero offset(1071.0f, 100.0f);
  for (int i = 0; i < 100; ++i) offset.update(1190.0f, false);
  CHECK(!offset.valid());
  Acs712Zero noisy(1071.0f, 100.0f);
  for (int i = 0; i < 100; ++i) noisy.update(i % 2 ? 1040.0f : 1100.0f, false);
  CHECK(!noisy.valid());
  Acs712Zero powered(1071.0f, 100.0f);
  for (int i = 0; i < 100; ++i) powered.update(1071.0f, true);
  CHECK(!powered.valid());
}

static void testVoltage() {
  const float ratio = (30.0f + 1.0f / (1.0f / 7.5f + 1.0f / 10.0f)) /
                      (1.0f / (1.0f / 7.5f + 1.0f / 10.0f));
  CHECK(near(ratio, 8.0f, 0.001f));
  CHECK(near(dividerBatteryVoltageV(2100, 8.0f), 16.8f, 0.001f));
  CHECK(near(dividerBatteryVoltageV(1600, 8.0f, 1.01f), 12.928f, 0.001f));
}

static void testLight() {
  CHECK(statusLightFor(false, true, true) == StatusLight::Off);
  CHECK(statusLightFor(true, false, false) == StatusLight::Steady);
  CHECK(statusLightFor(true, true, false) == StatusLight::SlowBlink);
  CHECK(statusLightFor(true, true, true) == StatusLight::FastBlink);
  int changesSteady = 0, changesSlow = 0, changesFast = 0;
  for (uint32_t t = 1; t < 10000; ++t) {
    CHECK(!statusLightLevel(StatusLight::Off, t));
    changesSteady += statusLightLevel(StatusLight::Steady, t) != statusLightLevel(StatusLight::Steady, t - 1);
    changesSlow += statusLightLevel(StatusLight::SlowBlink, t) != statusLightLevel(StatusLight::SlowBlink, t - 1);
    changesFast += statusLightLevel(StatusLight::FastBlink, t) != statusLightLevel(StatusLight::FastBlink, t - 1);
  }
  CHECK(statusLightLevel(StatusLight::Steady, 5) && changesSteady == 0);
  CHECK(changesSlow == 9);
  CHECK(changesFast == 79);

  LowBatteryMonitor battery(14.0f);
  CHECK(!battery.update(0, true, 13.0f));
  CHECK(!battery.update(2000, true, 13.0f));
  CHECK(!battery.update(2500, true, 14.5f));  // sag recovered
  CHECK(!battery.update(3000, true, 13.0f));
  CHECK(battery.update(6000, true, 13.0f));
  CHECK(battery.update(20000, true, 14.2f));  // inside the hysteresis
  CHECK(battery.update(21000, false, 0.0f));
  CHECK(battery.update(22000, true, 14.5f));
  CHECK(!battery.update(25000, true, 14.5f));
  for (uint32_t t = 26000; t < 40000; t += 100) CHECK(!battery.update(t, true, 0.3f));  // USB only
}

static ImuBodyAxes cross(ImuBodyAxes a, ImuBodyAxes b) {
  return ImuBodyAxes{a.left * b.up - a.up * b.left, a.up * b.forward - a.forward * b.up,
                     a.forward * b.left - a.left * b.forward};
}
static bool same(ImuBodyAxes a, float forward, float left, float up) {
  return near(a.forward, forward, 1e-5f) && near(a.left, left, 1e-5f) && near(a.up, up, 1e-5f);
}

static void testImu() {
  // The mapping selected by the build flag is the head mount here.
  CHECK(same(imuToBody(1, 0, 0), 1, 0, 0));   // sensor +X = forward
  CHECK(same(imuToBody(0, 0, 1), 0, 1, 0));   // sensor +Z = left
  CHECK(same(imuToBody(0, -1, 0), 0, 0, 1));  // sensor -Y = up
  // A rotation, not a mirror image: X x Y = Z must survive the mapping.
  const ImuBodyAxes z = cross(imuHeadMountToBody(1, 0, 0), imuHeadMountToBody(0, 1, 0));
  const ImuBodyAxes expected = imuHeadMountToBody(0, 0, 1);
  CHECK(same(z, expected.forward, expected.left, expected.up));
  // README checks. Level: +1 g up. Nose up: forward positive. Left side up:
  // left positive (an accelerometer reads up as positive). Left turn: +yaw.
  CHECK(same(imuToBody(0, -1, 0), 0, 0, 1));
  const float s = sinf(0.2f), c = cosf(0.2f);
  CHECK(imuToBody(s, -c, 0).forward > 0.19f);
  CHECK(imuToBody(0, -c, s).left > 0.19f);
  CHECK(imuToBody(0, -30, 0).up > 29.0f);
  // Accelerometer and gyro must agree: d(up)/dt = -w x up in the body frame.
  // Rolling right-side-down (w = +forward) raises the left side.
  const ImuBodyAxes rate = imuToBody(1, 0, 0), up = imuToBody(0, -1, 0);
  const ImuBodyAxes change = cross(rate, up);
  CHECK(same(ImuBodyAxes{-change.forward, -change.left, -change.up}, 0, 1, 0));
  // The previous mapping is unchanged when the option is off.
  CHECK(same(imuLegacyMountToBody(1, 2, 3), 2, 3, -1));
}

int main() {
  testRelayRadio();
  testRelayLinkLoss();
  testRelayHardStopAndCalibration();
  testRelayStudioDrive();
  testRelayClockWrap();
  testCurrent();
  testVoltage();
  testLight();
  testImu();
  printf("candidate host tests: %s\n", failures ? "FAIL" : "PASS");
  return failures ? 1 : 0;
}
