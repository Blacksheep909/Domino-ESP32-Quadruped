#pragma once

#include <stdint.h>

// Decides when the servo-power relay may be closed. Pure logic (no Arduino);
// main.cpp feeds it and writes the pin. This is not a certified safety device:
// a stuck relay contact leaves the servos powered. A hung control loop is reset
// by the watchdog after 5 s (main.cpp).
//
// Radio:       SA low, then SA high, with a live link and the stow pose
//              already commanded -> on. SA low, or loss of the link, first lets
//              the robot lie down and then switches off. After a loss of the
//              link SA must go low and high again.
// Studio:      a granted drive session (LIVE ARM + manual authority) does the
//              same without SA, because LIVE ARM itself needs SA low.
// Calibration: on while the calibration bench lease owns the outputs.
// Hard stop (E-stop, disarm, watchdog, fault): off at once.

#ifndef DOMINO_SERVO_RELAY_ENABLED
#define DOMINO_SERVO_RELAY_ENABLED 0
#endif
// 1: relay module closes with IN high (KY-019). 0: closes with IN low.
#ifndef DOMINO_SERVO_RELAY_ACTIVE_LEVEL
#define DOMINO_SERVO_RELAY_ACTIVE_LEVEL 1
#endif
static_assert(DOMINO_SERVO_RELAY_ACTIVE_LEVEL == 0 || DOMINO_SERVO_RELAY_ACTIVE_LEVEL == 1,
              "DOMINO_SERVO_RELAY_ACTIVE_LEVEL must be 0 or 1.");
// 1: a Studio drive session may switch servo power on. 0: only SA can.
#ifndef DOMINO_SERVO_RELAY_STUDIO_DRIVE
#define DOMINO_SERVO_RELAY_STUDIO_DRIVE 1
#endif

struct ServoRelayInputs {
  bool hardStop = false;      // E-stop, LIVE disarm, watchdog or fault
  bool calibration = false;   // calibration bench lease owns the outputs
  bool linkFresh = false;     // radio frames arriving now
  bool failsafe = true;       // radio lost long enough to stow
  bool studioDrive = false;   // LIVE armed and manual authority in use
  bool stowed = false;        // stow pose fully commanded, outputs enabled
  int saUs = 1000;
};

class ServoRelayGuard {
 public:
  enum class State : uint8_t { Off, On, Lowering, Calibration };

  static constexpr int kSaLowUs = 1400;
  static constexpr int kSaHighUs = 1600;
  static constexpr uint32_t kSwitchHoldMs = 150;
  static constexpr uint32_t kMinimumOffMs = 300;
  // Contact closure plus time for the servos to reach the stow pose.
  static constexpr uint32_t kMotionDelayMs = 500;
  // The command reaches stow before the legs do.
  static constexpr uint32_t kStowSettleMs = 500;
  // Longer than the slowest configurable stow; power goes off regardless.
  static constexpr uint32_t kLoweringTimeoutMs = 10000;

  // Returns true while the relay should be closed.
  bool update(uint32_t now, const ServoRelayInputs &in) {
    if (in.hardStop) {
      forceOff(now);
      return false;
    }
    if (in.calibration) {
      // Never carry power across a change of owner: the previous owner's
      // pulses are gone, so start again from a clean off period.
      if (state_ == State::On || state_ == State::Lowering) forceOff(now);
      resetArming();
      if (state_ == State::Off && offLongEnough(now)) state_ = State::Calibration;
      return powered();
    }
    if (state_ == State::Calibration) forceOff(now);
    if (state_ == State::Off) updateArming(now, in);
    else updatePowered(now, in);
    return powered();
  }

  // Immediate off, e.g. before receiver passthrough stops the control loop.
  void forceOff(uint32_t now) {
    if (powered()) {
      offAt_ = now;
      haveOffAt_ = true;
    }
    state_ = State::Off;
    lockedUntilOff_ = lowRequested_ = false;
    resetArming();
  }

  bool powered() const { return state_ != State::Off; }
  State state() const { return state_; }

  // False keeps the control loop in stow (off, contact closing, lying down).
  bool motionAllowed(uint32_t now) const {
    return state_ == State::On && !lockedUntilOff_ && now - onAt_ >= kMotionDelayMs;
  }

  const char *statusName() const {
    switch (state_) {
      case State::On: return "on";
      case State::Lowering: return "lowering";
      case State::Calibration: return "calibration";
      case State::Off: break;
    }
    return sawLow_ ? "off-raise-sa" : "off-lower-sa";
  }

 private:
  void resetArming() { sawLow_ = lowPending_ = highPending_ = studioPending_ = false; }

  bool offLongEnough(uint32_t now) const { return !haveOffAt_ || now - offAt_ >= kMinimumOffMs; }

  // True once `condition` has held for kSwitchHoldMs.
  static bool held(bool condition, uint32_t now, bool *pending, uint32_t *since) {
    if (!condition) {
      *pending = false;
      return false;
    }
    if (!*pending) {
      *pending = true;
      *since = now;
    }
    return now - *since >= kSwitchHoldMs;
  }

  void updateArming(uint32_t now, const ServoRelayInputs &in) {
    if (in.failsafe || !in.linkFresh) {
      resetArming();
      return;
    }
    if (held(in.saUs <= kSaLowUs, now, &lowPending_, &lowSince_)) sawLow_ = true;
    const bool radio = held(sawLow_ && in.saUs >= kSaHighUs && in.stowed, now,
                            &highPending_, &highSince_);
    const bool studio = held(in.studioDrive && in.stowed, now, &studioPending_, &studioSince_);
    if ((radio || studio) && offLongEnough(now)) {
      state_ = State::On;
      onAt_ = now;
      lockedUntilOff_ = lowRequested_ = false;
      resetArming();
    }
  }

  void updatePowered(uint32_t now, const ServoRelayInputs &in) {
    // A radio dropout shorter than the failsafe delay changes nothing here:
    // cutting power under a standing robot would drop it.
    if (in.failsafe) lockedUntilOff_ = true;
    const bool wanted = !lockedUntilOff_ && (in.studioDrive || in.saUs > kSaLowUs);
    if (wanted) {
      lowRequested_ = false;
      state_ = State::On;
      return;
    }
    if (state_ != State::Lowering) {
      const bool requested = held(true, now, &lowRequested_, &lowRequestedAt_);
      if (!lockedUntilOff_ && !requested) return;
      state_ = State::Lowering;
      loweringAt_ = now;
      stowPending_ = false;
    }
    if (!in.stowed) {
      stowPending_ = false;
    } else if (!stowPending_) {
      stowPending_ = true;
      stowedAt_ = now;
    }
    if ((stowPending_ && now - stowedAt_ >= kStowSettleMs) ||
        now - loweringAt_ >= kLoweringTimeoutMs) {
      forceOff(now);
    }
  }

  State state_ = State::Off;
  bool haveOffAt_ = false;
  bool lockedUntilOff_ = false;
  bool lowRequested_ = false;
  bool stowPending_ = false;
  bool sawLow_ = false;
  bool lowPending_ = false;
  bool highPending_ = false;
  bool studioPending_ = false;
  uint32_t offAt_ = 0;
  uint32_t onAt_ = 0;
  uint32_t loweringAt_ = 0;
  uint32_t lowRequestedAt_ = 0;
  uint32_t stowedAt_ = 0;
  uint32_t lowSince_ = 0;
  uint32_t highSince_ = 0;
  uint32_t studioSince_ = 0;
};
