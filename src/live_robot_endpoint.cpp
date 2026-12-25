#include "live_robot_endpoint.h"

#include <ArduinoJson.h>
#include <Preferences.h>
#include <esp_system.h>
#include <math.h>
#include <string.h>

#if __has_include("live_robot_secrets.h")
#include "live_robot_secrets.h"
#endif

#ifndef DOMINO_LIVE_WIFI_ENABLED
#define DOMINO_LIVE_WIFI_ENABLED 0
#endif
#ifndef DOMINO_LIVE_WIFI_SSID
#define DOMINO_LIVE_WIFI_SSID ""
#endif
#ifndef DOMINO_LIVE_WIFI_PASSWORD
#define DOMINO_LIVE_WIFI_PASSWORD ""
#endif
#ifndef DOMINO_LIVE_WIFI_HOSTNAME
#define DOMINO_LIVE_WIFI_HOSTNAME "domino-robot"
#endif
#ifndef DOMINO_LIVE_WIFI_PORT
#define DOMINO_LIVE_WIFI_PORT 8766
#endif
#ifndef DOMINO_LIVE_BLUETOOTH_ENABLED
#define DOMINO_LIVE_BLUETOOTH_ENABLED 0
#endif
#ifndef DOMINO_LIVE_BLUETOOTH_NAME
#define DOMINO_LIVE_BLUETOOTH_NAME "Domino-LIVE"
#endif
#ifndef DOMINO_LIVE_BLUETOOTH_PIN
#define DOMINO_LIVE_BLUETOOTH_PIN ""
#endif
#ifndef DOMINO_LIVE_LINK_KEY
#define DOMINO_LIVE_LINK_KEY ""
#endif
#ifndef DOMINO_POWER_CRITICAL_VOLTAGE_MV
#define DOMINO_POWER_CRITICAL_VOLTAGE_MV 12800
#endif
#ifndef DOMINO_POWER_FAULT_RECOVERY_VOLTAGE_MV
#define DOMINO_POWER_FAULT_RECOVERY_VOLTAGE_MV 13600
#endif

#if DOMINO_LIVE_WIFI_ENABLED
#include <WiFi.h>
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
#include <BluetoothSerial.h>
#endif

#include "calibration_storage.h"
#include "crsf.h"
#include "droid_voice.h"
#include "personality.h"
#include "face.h"
#include "depth_sensor.h"
#include "calibration_lease.h"
#include "gait_profile.h"
#include "i2c_bus.h"
#include "imu.h"
#include "leg_controller.h"
#include "loop_diagnostics.h"
#include "motion_smoothing.h"
#include "imu_mount.h"
#include "board_pins.h"
#include "power_monitor.h"
#include "power_fault_guard.h"
#include "policy_runner.h"

extern "C" void dominoPolicyTelemetry(uint32_t *lastUs, uint32_t *maxUs, uint32_t *steps, bool *latched);

namespace {
constexpr char kProtocol[] = "domino-robot-link-v1";
constexpr uint32_t kTelemetryIntervalMs = 100;
constexpr uint32_t kHelloIntervalMs = 2000;
constexpr uint32_t kReceiverPassthroughBaud = 115200;
constexpr uint32_t kWatchdogMs = 400;
constexpr uint32_t kLinkStatsFreshMs = 1000;
constexpr float kCalibrationMaxSpeedDegPerSec = 5.0f;
constexpr float kCalibrationJogLimitDeg = 10.0f;
constexpr char kCalibrationNamespace[] = "domino-cal";
constexpr char kCalibrationActiveKey[] = "active2";
constexpr char kCalibrationBackupKey[] = "backup2";
constexpr char kCalibrationLegacyKey[] = "active";  // firmware <= 0.8.15, read-only
constexpr uint32_t kSmoothingMagic = 0x44534d4f;  // DSMO
constexpr char kSmoothingNamespace[] = "domino-smooth";
constexpr uint32_t kGaitMagic = 0x44474149;  // DGAI
constexpr char kGaitNamespace[] = "domino-gait";
constexpr uint32_t kTransportOwnerIdleMs = 2000;
constexpr uint32_t kWirelessAuthenticationMs = 2000;
constexpr uint32_t kLowVoltageFaultHoldMs = 750;
constexpr float kPowerCriticalVoltageV = DOMINO_POWER_CRITICAL_VOLTAGE_MV / 1000.0f;
constexpr float kPowerFaultRecoveryVoltageV = DOMINO_POWER_FAULT_RECOVERY_VOLTAGE_MV / 1000.0f;
static_assert(DOMINO_POWER_FAULT_RECOVERY_VOLTAGE_MV > DOMINO_POWER_CRITICAL_VOLTAGE_MV,
              "Power fault recovery voltage must exceed the critical threshold");

#if DOMINO_LIVE_WIFI_ENABLED
static_assert(sizeof(DOMINO_LIVE_WIFI_SSID) > 1, "Wi-Fi SSID must not be empty");
static_assert(sizeof(DOMINO_LIVE_WIFI_PASSWORD) >= 9, "Wi-Fi password must contain at least 8 characters");
WiFiServer wifiServer(DOMINO_LIVE_WIFI_PORT);
WiFiClient wifiClient;
bool wifiServerStarted = false;
bool wifiAuthenticated = false;
uint32_t wifiAcceptedMs = 0;
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
static_assert(sizeof(DOMINO_LIVE_BLUETOOTH_PIN) >= 5 && sizeof(DOMINO_LIVE_BLUETOOTH_PIN) <= 17,
              "Bluetooth PIN must contain 4-16 characters");
BluetoothSerial bluetoothSerial;
bool bluetoothAuthenticated = false;
bool bluetoothHadClient = false;
uint32_t bluetoothAcceptedMs = 0;
#endif
#if DOMINO_LIVE_WIFI_ENABLED || DOMINO_LIVE_BLUETOOTH_ENABLED
static_assert(sizeof(DOMINO_LIVE_LINK_KEY) >= 17,
              "Wireless LIVE transports require a link key of at least 16 characters");
#endif

enum class LiveTransport : uint8_t { None, Usb, Wifi, Bluetooth };

LiveRobotState state = LiveRobotState::Disarmed;
// Standalone CRSF control is available after boot. A LIVE disarm, E-stop,
// watchdog or fault latches it off; an accepted LIVE arm or a physical reboot
// restores it. A calibration bench session suspends it and gives it back when
// the session ends (see endCalibrationSession).
bool radioControlEnabled = true;
LiveRobotPoseSnapshot expectedPose{};
float expectedFootTargetsMm[4][3] = {};
uint32_t lastTelemetryMs = 0;
uint32_t lastHelloMs = 0;
uint32_t lastDetailedTelemetryMs = 0;
uint32_t lastHeartbeatMs = 0;
uint32_t lastHeartbeatSequence = 0;
bool haveHeartbeatSequence = false;
uint32_t loopRateWindowStartedMs = 0;
uint32_t loopRateIterations = 0;
float measuredLoopRateHz = 0.0f;
uint32_t previousLoopMs = 0;
uint32_t maximumLoopGapMs = 0;
uint32_t telemetryTxSkipped = 0;
uint32_t bootId = 0;
uint8_t controlBodyMode = 0;
bool controlAwaitingStickCenter = false;
bool benchMode = false;
const char *servoPowerStatus = nullptr;  // null: built without the relay
CalibrationLease calibrationLease;
bool receiverPassthroughPending = false;
bool receiverPassthroughActive = false;
String usbInputLine;
#if DOMINO_LIVE_WIFI_ENABLED
String wifiInputLine;
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
String bluetoothInputLine;
#endif
LiveTransport commandOwner = LiveTransport::None;
uint32_t lastOwnerCommandMs = 0;
bool calibrationJogActive = false;
bool calibrationChannelActive = false;
uint8_t calibrationChannel = 0;
uint8_t calibrationPhysicalChannel = 0;
float calibrationTargetDeg = 135.0f;
float calibrationCurrentDeg = 135.0f;
uint32_t calibrationUpdatedMs = 0;
ManualControlGuard manualGuard;
PowerFaultGuard powerFaultGuard(kPowerCriticalVoltageV, kPowerFaultRecoveryVoltageV,
                                kLowVoltageFaultHoldMs);
char faultReason[96] = {};

CalibrationSource calibrationSource = CalibrationSource::DefaultEmpty;
char calibrationLoadDetail[64] = "not-loaded";

struct StoredMotionSmoothingSettings {
  uint32_t magic;
  MotionSmoothingSettings settings;
  uint32_t checksum;
};

// Firmware 0.2.27 stored schema v1 without the enable switch. Preserve the
// original binary layout so an update retains the user's tuned rates.
struct MotionSmoothingSettingsV1 {
  uint16_t schemaVersion;
  uint64_t updatedAt;
  float heightRateMmPerSec;
  float rollRateDegPerSec;
  float pitchRateDegPerSec;
  float yawRateDegPerSec;
  float tiltInputDeadband;
};

struct StoredMotionSmoothingSettingsV1 {
  uint32_t magic;
  MotionSmoothingSettingsV1 settings;
  uint32_t checksum;
};

// Retained solely to migrate the two-slot NVS profile written by firmware 0.6.
// Keep this layout byte-for-byte compatible with gait schema v1.
struct GaitProfileSettingsV1 {
  bool enabled;
  char preset[12];
  float cadenceHz;
  float strideMm;
  float liftMm;
  float dutyFactor;
  float bodyHeightMm;
  float stanceWidthMm;
  float turnGain;
  float responseMs;
  float swingShape;
  float diagonalPhase;
};

struct GaitProfileV1 {
  uint16_t schemaVersion;
  uint64_t updatedAt;
  char name[33];
  GaitProfileSettingsV1 settings;
};

struct StoredGaitProfileV1 {
  uint32_t magic;
  GaitProfileV1 profile;
  uint32_t checksum;
};

struct StoredGaitProfile {
  uint32_t magic;
  GaitProfile profile;
  uint32_t checksum;
};

uint8_t activeGaitSlot = 0;
bool gaitRollbackAvailable = false;

uint32_t checksumBytes(const uint8_t *bytes, size_t length) {
  uint32_t hash = 2166136261u;
  for (size_t index = 0; index < length; ++index) {
    hash ^= bytes[index];
    hash *= 16777619u;
  }
  return hash;
}

void noteCalibrationLoad(CalibrationSource source, const char *detail) {
  calibrationSource = source;
  snprintf(calibrationLoadDetail, sizeof(calibrationLoadDetail), "%s", detail ? detail : "");
}

// Reads one explicit-layout record. `present` reports whether the key held any
// bytes at all, so an empty chip is distinguishable from an unreadable one.
CalibrationDecodeResult readCalibrationRecord(Preferences &preferences, const char *key,
                                              bool legacy, ServoCalibrationProfile *profile,
                                              bool *present) {
  uint8_t buffer[sizeof(LegacyStoredCalibrationProfile) > kCalibrationRecordSize
                     ? sizeof(LegacyStoredCalibrationProfile) : kCalibrationRecordSize];
  const size_t length = preferences.getBytesLength(key);
  *present = length > 0;
  if (length == 0 || length > sizeof(buffer) ||
      preferences.getBytes(key, buffer, length) != length) {
    return CalibrationDecodeResult::WrongSize;
  }
  return legacy ? decodeLegacyCalibrationRecord(buffer, length, profile)
                : decodeCalibrationRecord(buffer, length, profile);
}

// Load order: current record, previous record, then the firmware <= 0.8.15
// raw blob. A usable record from any of them keeps the robot's calibration.
// Defaults are used only when nothing usable exists, and the reason is
// recorded so Studio can warn instead of showing a stale or wrong profile.
bool loadCalibrationProfile() {
  Preferences preferences;
  if (!preferences.begin(kCalibrationNamespace, true)) {
    noteCalibrationLoad(CalibrationSource::DefaultEmpty, "namespace-unavailable");
    return false;
  }
  struct Candidate { const char *key; bool legacy; CalibrationSource source; };
  const Candidate candidates[] = {
      {kCalibrationActiveKey, false, CalibrationSource::Nvs},
      {kCalibrationBackupKey, false, CalibrationSource::NvsBackup},
      {kCalibrationLegacyKey, true, CalibrationSource::NvsLegacy},
  };
  bool anyPresent = false;
  char firstFailure[64] = "";
  for (const Candidate &candidate : candidates) {
    ServoCalibrationProfile profile{};
    bool present = false;
    const CalibrationDecodeResult result =
        readCalibrationRecord(preferences, candidate.key, candidate.legacy, &profile, &present);
    anyPresent = anyPresent || present;
    if (result == CalibrationDecodeResult::Ok && setServoCalibrationProfile(profile)) {
      preferences.end();
      noteCalibrationLoad(candidate.source, firstFailure);
      return true;
    }
    if (present && !firstFailure[0]) {
      snprintf(firstFailure, sizeof(firstFailure), "%s:%s", candidate.key,
               calibrationDecodeResultName(result));
    }
  }
  preferences.end();
  noteCalibrationLoad(anyPresent ? CalibrationSource::DefaultFallback
                                 : CalibrationSource::DefaultEmpty,
                      anyPresent ? firstFailure : "no-stored-profile");
  return false;
}

bool persistCalibrationProfile(const ServoCalibrationProfile &profile) {
  uint8_t candidate[kCalibrationRecordSize];
  if (encodeCalibrationRecord(profile, candidate, sizeof(candidate)) != sizeof(candidate)) return false;
  // Keep the profile being replaced as a recoverable backup. Skipped when the
  // robot is running defaults, which are not worth preserving. A failed backup
  // is not fatal: the primary write below is still verified before success.
  uint8_t previous[kCalibrationRecordSize];
  const bool havePrevious = !calibrationSourceIsDefault(calibrationSource) &&
      encodeCalibrationRecord(servoCalibrationProfile(), previous, sizeof(previous)) ==
          sizeof(previous);
  Preferences writer;
  if (!writer.begin(kCalibrationNamespace, false)) return false;
  if (havePrevious) writer.putBytes(kCalibrationBackupKey, previous, sizeof(previous));
  // NVS blob replacement is atomic at the key level; the read-back below proves it.
  const bool written = writer.putBytes(kCalibrationActiveKey, candidate, sizeof(candidate)) ==
      sizeof(candidate);
  writer.end();
  if (!written) return false;

  Preferences verifier;
  if (!verifier.begin(kCalibrationNamespace, true)) return false;
  uint8_t verified[kCalibrationRecordSize];
  const bool verifiedRead = verifier.getBytesLength(kCalibrationActiveKey) == sizeof(verified) &&
      verifier.getBytes(kCalibrationActiveKey, verified, sizeof(verified)) == sizeof(verified);
  verifier.end();
  ServoCalibrationProfile decoded{};
  const bool exactMatch = verifiedRead && memcmp(verified, candidate, sizeof(candidate)) == 0 &&
      decodeCalibrationRecord(verified, sizeof(verified), &decoded) == CalibrationDecodeResult::Ok;
  if (!exactMatch || !setServoCalibrationProfile(profile)) return false;
  noteCalibrationLoad(CalibrationSource::Nvs, "");
  return true;
}

StoredMotionSmoothingSettings storedSmoothingFor(const MotionSmoothingSettings &settings) {
  StoredMotionSmoothingSettings stored{};
  stored.magic = kSmoothingMagic;
  stored.settings = settings;
  stored.checksum = checksumBytes(
      reinterpret_cast<const uint8_t *>(&stored.settings), sizeof(stored.settings));
  return stored;
}

bool storedSmoothingValid(const StoredMotionSmoothingSettings &stored) {
  return stored.magic == kSmoothingMagic &&
         stored.checksum == checksumBytes(
             reinterpret_cast<const uint8_t *>(&stored.settings), sizeof(stored.settings)) &&
         validateMotionSmoothingSettings(stored.settings);
}

bool migrateStoredSmoothingV1(const StoredMotionSmoothingSettingsV1 &stored,
                              MotionSmoothingSettings *migrated) {
  if (!migrated || stored.magic != kSmoothingMagic ||
      stored.settings.schemaVersion != 1 ||
      stored.checksum != checksumBytes(
          reinterpret_cast<const uint8_t *>(&stored.settings), sizeof(stored.settings))) return false;
  MotionSmoothingSettings settings = defaultMotionSmoothingSettings();
  settings.updatedAt = stored.settings.updatedAt;
  settings.heightRateMmPerSec = stored.settings.heightRateMmPerSec;
  settings.rollRateDegPerSec = stored.settings.rollRateDegPerSec;
  settings.pitchRateDegPerSec = stored.settings.pitchRateDegPerSec;
  settings.yawRateDegPerSec = stored.settings.yawRateDegPerSec;
  settings.tiltInputDeadband = stored.settings.tiltInputDeadband;
  if (!validateMotionSmoothingSettings(settings)) return false;
  *migrated = settings;
  return true;
}

bool loadMotionSmoothingSettings() {
  Preferences preferences;
  if (!preferences.begin(kSmoothingNamespace, true)) return false;
  // Saved under its own key so the smoothing record's layout is unchanged.
  if (!setRightStickSteerBlend(preferences.getFloat("steerBlend", kDefaultRightStickSteerBlend))) {
    setRightStickSteerBlend(kDefaultRightStickSteerBlend);
  }
  const size_t length = preferences.getBytesLength("active");
  StoredMotionSmoothingSettings stored{};
  if (length == sizeof(stored) &&
      preferences.getBytes("active", &stored, sizeof(stored)) == sizeof(stored) &&
      storedSmoothingValid(stored)) {
    preferences.end();
    return setMotionSmoothingSettings(stored.settings);
  }
  StoredMotionSmoothingSettingsV1 legacy{};
  MotionSmoothingSettings migrated{};
  const bool read = length == sizeof(legacy) &&
      preferences.getBytes("active", &legacy, sizeof(legacy)) == sizeof(legacy) &&
      migrateStoredSmoothingV1(legacy, &migrated);
  preferences.end();
  return read && setMotionSmoothingSettings(migrated);
}

bool persistMotionSmoothingSettings(const MotionSmoothingSettings &settings, float steerBlend) {
  if (!validateMotionSmoothingSettings(settings) || !validRightStickSteerBlend(steerBlend)) return false;
  const StoredMotionSmoothingSettings candidate = storedSmoothingFor(settings);
  Preferences writer;
  if (!writer.begin(kSmoothingNamespace, false)) return false;
  const bool written = writer.putBytes("active", &candidate, sizeof(candidate)) == sizeof(candidate) &&
      writer.putFloat("steerBlend", steerBlend) == sizeof(float);
  writer.end();
  if (!written) return false;

  Preferences verifier;
  if (!verifier.begin(kSmoothingNamespace, true)) return false;
  StoredMotionSmoothingSettings verified{};
  const bool read = verifier.getBytes("active", &verified, sizeof(verified)) == sizeof(verified);
  const float verifiedBlend = verifier.getFloat("steerBlend", NAN);
  verifier.end();
  return read && storedSmoothingValid(verified) &&
         memcmp(&candidate, &verified, sizeof(candidate)) == 0 &&
         verifiedBlend == steerBlend &&
         setMotionSmoothingSettings(settings) && setRightStickSteerBlend(steerBlend);
}

StoredGaitProfile storedGaitFor(const GaitProfile &profile) {
  StoredGaitProfile stored{};
  stored.magic = kGaitMagic;
  stored.profile = profile;
  stored.checksum = checksumBytes(
      reinterpret_cast<const uint8_t *>(&stored.profile), sizeof(stored.profile));
  return stored;
}

bool storedGaitValid(const StoredGaitProfile &stored) {
  return stored.magic == kGaitMagic &&
      stored.checksum == checksumBytes(
          reinterpret_cast<const uint8_t *>(&stored.profile), sizeof(stored.profile)) &&
      validateGaitProfile(stored.profile);
}

bool migrateStoredGaitV1(const StoredGaitProfileV1 &stored, StoredGaitProfile *migrated) {
  if (!migrated || stored.magic != kGaitMagic || stored.profile.schemaVersion != 1 ||
      stored.checksum != checksumBytes(
          reinterpret_cast<const uint8_t *>(&stored.profile), sizeof(stored.profile))) return false;
  GaitProfile profile = defaultGaitProfile();
  profile.updatedAt = stored.profile.updatedAt;
  memcpy(profile.name, stored.profile.name, sizeof(profile.name));
  profile.name[sizeof(profile.name) - 1] = '\0';
  profile.settings.enabled = stored.profile.settings.enabled;
  memcpy(profile.settings.preset, stored.profile.settings.preset, sizeof(profile.settings.preset));
  profile.settings.preset[sizeof(profile.settings.preset) - 1] = '\0';
  profile.settings.cadenceHz = stored.profile.settings.cadenceHz;
  profile.settings.strideMm = stored.profile.settings.strideMm;
  profile.settings.liftMm = stored.profile.settings.liftMm;
  profile.settings.dutyFactor = stored.profile.settings.dutyFactor;
  profile.settings.bodyHeightMm = stored.profile.settings.bodyHeightMm;
  profile.settings.stanceWidthMm = stored.profile.settings.stanceWidthMm;
  profile.settings.turnGain = stored.profile.settings.turnGain;
  profile.settings.responseMs = stored.profile.settings.responseMs;
  profile.settings.swingShape = stored.profile.settings.swingShape;
  profile.settings.diagonalPhase = stored.profile.settings.diagonalPhase;
  if (!strcmp(profile.settings.preset, "balanced")) {
    profile.settings.maxForwardScale = 0.80f;
    profile.settings.maxTurnScale = 0.70f;
  } else if (!strcmp(profile.settings.preset, "fast")) {
    profile.settings.maxForwardScale = 1.0f;
    profile.settings.maxTurnScale = 0.90f;
  }
  if (!validateGaitProfile(profile)) return false;
  *migrated = storedGaitFor(profile);
  return true;
}

bool readGaitSlot(Preferences &preferences, uint8_t slot, StoredGaitProfile *stored) {
  const char *key = slot == 0 ? "slot0" : "slot1";
  if (!stored) return false;
  const size_t length = preferences.getBytesLength(key);
  if (length == sizeof(*stored)) {
    return preferences.getBytes(key, stored, sizeof(*stored)) == sizeof(*stored) &&
        storedGaitValid(*stored);
  }
  if (length == sizeof(StoredGaitProfileV1)) {
    StoredGaitProfileV1 legacy{};
    return preferences.getBytes(key, &legacy, sizeof(legacy)) == sizeof(legacy) &&
        migrateStoredGaitV1(legacy, stored);
  }
  return false;
}

bool loadGaitProfile() {
  Preferences preferences;
  if (!preferences.begin(kGaitNamespace, true)) return false;
  const uint8_t preferred = preferences.getUChar("active", 0) > 0 ? 1 : 0;
  StoredGaitProfile selected{};
  StoredGaitProfile alternate{};
  const bool selectedValid = readGaitSlot(preferences, preferred, &selected);
  const bool alternateValid = readGaitSlot(preferences, 1 - preferred, &alternate);
  preferences.end();
  if (selectedValid && setGaitProfile(selected.profile)) {
    activeGaitSlot = preferred;
    gaitRollbackAvailable = alternateValid;
    return true;
  }
  if (alternateValid && setGaitProfile(alternate.profile)) {
    activeGaitSlot = 1 - preferred;
    gaitRollbackAvailable = false;
    return true;
  }
  return false;
}

bool persistGaitProfile(const GaitProfile &profile) {
  if (!validateGaitProfile(profile)) return false;
  Preferences preferences;
  if (!preferences.begin(kGaitNamespace, false)) return false;
  // Seed the first slot with the currently running safe/default profile so
  // the very first browser apply is also recoverable.
  StoredGaitProfile current{};
  if (!readGaitSlot(preferences, activeGaitSlot, &current)) {
    current = storedGaitFor(gaitProfile());
    const char *currentKey = activeGaitSlot == 0 ? "slot0" : "slot1";
    if (preferences.putBytes(currentKey, &current, sizeof(current)) != sizeof(current)) {
      preferences.end();
      return false;
    }
  }
  const uint8_t candidateSlot = 1 - activeGaitSlot;
  const char *candidateKey = candidateSlot == 0 ? "slot0" : "slot1";
  const StoredGaitProfile candidate = storedGaitFor(profile);
  bool success = preferences.putBytes(candidateKey, &candidate, sizeof(candidate)) == sizeof(candidate);
  StoredGaitProfile verified{};
  success = success && readGaitSlot(preferences, candidateSlot, &verified);
  success = success && preferences.putUChar("active", candidateSlot) == 1;
  preferences.end();
  if (!success || !setGaitProfile(verified.profile)) return false;
  activeGaitSlot = candidateSlot;
  gaitRollbackAvailable = true;
  return true;
}

bool revertGaitProfile() {
  if (!gaitRollbackAvailable) return false;
  Preferences preferences;
  if (!preferences.begin(kGaitNamespace, false)) return false;
  const uint8_t previousSlot = 1 - activeGaitSlot;
  StoredGaitProfile previous{};
  const bool success = readGaitSlot(preferences, previousSlot, &previous) &&
      preferences.putUChar("active", previousSlot) == 1;
  preferences.end();
  if (!success || !setGaitProfile(previous.profile)) return false;
  activeGaitSlot = previousSlot;
  return true;
}

bool copyBoundedString(JsonVariantConst source, char *destination, size_t capacity) {
  const char *value = source.as<const char *>();
  if (!value || !destination || capacity == 0 || strlen(value) >= capacity) return false;
  strcpy(destination, value);
  return true;
}

bool parseGaitProfile(JsonObjectConst source, GaitProfile *profile) {
  if (!profile || source.isNull() ||
      (source["schemaVersion"] | 0) != DOMINO_GAIT_SCHEMA_VERSION ||
      strcmp(source["robot"] | "", "domino-esp32-quadruped")) return false;
  GaitProfile candidate{};
  candidate.schemaVersion = DOMINO_GAIT_SCHEMA_VERSION;
  candidate.updatedAt = source["updatedAt"] | static_cast<uint64_t>(0);
  JsonObjectConst settings = source["settings"].as<JsonObjectConst>();
  if (!copyBoundedString(source["name"], candidate.name, sizeof(candidate.name)) ||
      !copyBoundedString(settings["preset"], candidate.settings.preset,
                         sizeof(candidate.settings.preset))) return false;
  candidate.settings.enabled = settings["enabled"] | false;
  candidate.settings.cadenceHz = settings["cadenceHz"] | NAN;
  candidate.settings.strideMm = settings["strideMm"] | NAN;
  candidate.settings.liftMm = settings["liftMm"] | NAN;
  candidate.settings.dutyFactor = settings["dutyFactor"] | NAN;
  candidate.settings.bodyHeightMm = settings["bodyHeightMm"] | NAN;
  candidate.settings.stanceWidthMm = settings["stanceWidthMm"] | NAN;
  candidate.settings.turnGain = settings["turnGain"] | NAN;
  candidate.settings.responseMs = settings["responseMs"] | NAN;
  candidate.settings.swingShape = settings["swingShape"] | NAN;
  candidate.settings.diagonalPhase = settings["diagonalPhase"] | NAN;
  candidate.settings.touchdownXMm = settings["touchdownXMm"] | NAN;
  candidate.settings.maxForwardScale = settings["maxForwardScale"] | NAN;
  candidate.settings.maxTurnScale = settings["maxTurnScale"] | NAN;
  if (!validateGaitProfile(candidate)) return false;
  *profile = candidate;
  return true;
}

void addGaitProfile(JsonObject target, const GaitProfile &profile) {
  target["schemaVersion"] = profile.schemaVersion;
  target["robot"] = "domino-esp32-quadruped";
  target["name"] = profile.name;
  target["updatedAt"] = profile.updatedAt;
  target["source"] = "robot";
  JsonObject settings = target["settings"].to<JsonObject>();
  settings["enabled"] = profile.settings.enabled;
  settings["preset"] = profile.settings.preset;
  settings["cadenceHz"] = profile.settings.cadenceHz;
  settings["strideMm"] = profile.settings.strideMm;
  settings["liftMm"] = profile.settings.liftMm;
  settings["dutyFactor"] = profile.settings.dutyFactor;
  settings["bodyHeightMm"] = profile.settings.bodyHeightMm;
  settings["stanceWidthMm"] = profile.settings.stanceWidthMm;
  settings["turnGain"] = profile.settings.turnGain;
  settings["responseMs"] = profile.settings.responseMs;
  settings["swingShape"] = profile.settings.swingShape;
  settings["diagonalPhase"] = profile.settings.diagonalPhase;
  settings["touchdownXMm"] = profile.settings.touchdownXMm;
  settings["maxForwardScale"] = profile.settings.maxForwardScale;
  settings["maxTurnScale"] = profile.settings.maxTurnScale;
}

bool parseCalibrationProfile(JsonObjectConst source, ServoCalibrationProfile *profile) {
  if (!profile || source.isNull() || (source["schemaVersion"] | 0) != DOMINO_CALIBRATION_SCHEMA_VERSION ||
      strcmp(source["robot"] | "", "domino-esp32-quadruped")) return false;
  JsonArrayConst joints = source["joints"].as<JsonArrayConst>();
  if (joints.size() != DOMINO_DRIVEN_JOINT_COUNT) return false;
  ServoCalibrationProfile candidate{};
  candidate.schemaVersion = DOMINO_CALIBRATION_SCHEMA_VERSION;
  candidate.savedAt = source["savedAt"] | static_cast<uint64_t>(0);
  uint8_t index = 0;
  for (JsonObjectConst joint : joints) {
    // Validate before narrowing: 256 must not wrap to channel 0, nor 257
    // become direction +1. Rejected imports leave the active NVS untouched.
    if (!joint["logicalChannel"].is<uint8_t>() || !joint["channel"].is<uint8_t>() ||
        !joint["direction"].is<int>() ||
        (joint["direction"].as<int>() != -1 && joint["direction"].as<int>() != 1)) return false;
    candidate.joints[index++] = {
        static_cast<uint8_t>(joint["logicalChannel"] | 255),
        static_cast<uint8_t>(joint["channel"] | 255),
        joint["offsetDeg"] | NAN,
        static_cast<int8_t>(joint["direction"] | 0),
        joint["minimumDeg"] | NAN,
        joint["maximumDeg"] | NAN,
    };
  }
  if (!validateServoCalibrationProfile(candidate)) return false;
  *profile = candidate;
  return true;
}

void addCalibrationProfile(JsonObject target, const ServoCalibrationProfile &profile) {
  target["schemaVersion"] = profile.schemaVersion;
  target["robot"] = "domino-esp32-quadruped";
  target["savedAt"] = profile.savedAt;
  JsonArray joints = target["joints"].to<JsonArray>();
  for (const ServoCalibrationJoint &joint : profile.joints) {
    JsonObject item = joints.add<JsonObject>();
    item["logicalChannel"] = joint.logicalChannel;
    item["channel"] = joint.channel;
    item["offsetDeg"] = joint.offsetDeg;
    item["direction"] = joint.direction;
    item["minimumDeg"] = joint.minimumDeg;
    item["maximumDeg"] = joint.maximumDeg;
  }
}

// Tells Studio which stored record (if any) produced the active profile. A
// `default-*` source means the robot is NOT running a saved calibration.
void addCalibrationOrigin(JsonObject target) {
  target["source"] = calibrationSourceName(calibrationSource);
  target["usingDefaults"] = calibrationSourceIsDefault(calibrationSource);
  target["savedAt"] = servoCalibrationProfile().savedAt;
  if (calibrationLoadDetail[0]) target["detail"] = calibrationLoadDetail;
}

// Optional field: absent keeps the current value (older Studio does not send it).
bool parseRightStickSteerBlend(JsonObjectConst source, float *steerBlend) {
  if (!steerBlend) return false;
  *steerBlend = rightStickSteerBlend();
  if (source.isNull() || source["rightStickSteerBlend"].isNull()) return true;
  const float value = source["rightStickSteerBlend"] | NAN;
  if (!validRightStickSteerBlend(value)) return false;
  *steerBlend = value;
  return true;
}

bool parseMotionSmoothingSettings(JsonObjectConst source, MotionSmoothingSettings *settings) {
  if (!settings || source.isNull() ||
      (source["schemaVersion"] | 0) != DOMINO_MOTION_SMOOTHING_SCHEMA_VERSION ||
      strcmp(source["robot"] | "", "domino-esp32-quadruped") ||
      !source["enabled"].is<bool>()) return false;
  MotionSmoothingSettings candidate{};
  candidate.schemaVersion = DOMINO_MOTION_SMOOTHING_SCHEMA_VERSION;
  candidate.updatedAt = source["updatedAt"] | static_cast<uint64_t>(0);
  candidate.heightRateMmPerSec = source["heightRateMmPerSec"] | NAN;
  candidate.rollRateDegPerSec = source["rollRateDegPerSec"] | NAN;
  candidate.pitchRateDegPerSec = source["pitchRateDegPerSec"] | NAN;
  candidate.yawRateDegPerSec = source["yawRateDegPerSec"] | NAN;
  candidate.tiltInputDeadband = source["tiltInputDeadband"] | NAN;
  candidate.enabled = source["enabled"].as<bool>();
  if (!validateMotionSmoothingSettings(candidate)) return false;
  *settings = candidate;
  return true;
}

void addMotionSmoothingSettings(JsonObject target, const MotionSmoothingSettings &settings) {
  target["schemaVersion"] = settings.schemaVersion;
  target["robot"] = "domino-esp32-quadruped";
  target["updatedAt"] = settings.updatedAt;
  target["heightRateMmPerSec"] = settings.heightRateMmPerSec;
  target["rollRateDegPerSec"] = settings.rollRateDegPerSec;
  target["pitchRateDegPerSec"] = settings.pitchRateDegPerSec;
  target["yawRateDegPerSec"] = settings.yawRateDegPerSec;
  target["tiltInputDeadband"] = settings.tiltInputDeadband;
  target["enabled"] = settings.enabled;
  target["rightStickSteerBlend"] = rightStickSteerBlend();
}

const char* stateName() {
  switch (state) {
    case LiveRobotState::Disarmed: return "disarmed";
    case LiveRobotState::Armed: return "armed";
    case LiveRobotState::Estopped: return "estopped";
    case LiveRobotState::Watchdog: return "watchdog";
    default: return "fault";
  }
}

uint16_t txPowerMw(uint8_t code) {
  static constexpr uint16_t powers[] = {0, 10, 25, 100, 500, 1000, 2000, 250, 50};
  return code < sizeof(powers) / sizeof(powers[0]) ? powers[code] : 0;
}

void writeDocument(JsonDocument &document, bool bestEffort = false) {
  // ArduinoJson's Stream writer calls write() for each byte. On ESP32 that
  // turns a ~1.3 KB telemetry document into hundreds of UART queue operations
  // and can stall the physical control loop. Serialize once, then send one
  // bounded block to every active transport.
  static constexpr size_t kDocumentBufferBytes = 8192;
  static char output[kDocumentBufferBytes];
  const size_t length = serializeJson(document, output, kDocumentBufferBytes - 1);
  if (length == 0 || length >= kDocumentBufferBytes - 1) return;
  output[length] = '\n';
  // Periodic USB telemetry must not wait for UART transmit-ring space.
  // Skip a whole line if the TX ring is full; never emit a partial JSON line.
  if (!bestEffort || Serial.availableForWrite() >= static_cast<int>(length + 1)) {
    Serial.write(reinterpret_cast<const uint8_t *>(output), length + 1);
  } else {
    ++telemetryTxSkipped;
  }
#if DOMINO_LIVE_WIFI_ENABLED
  if (wifiClient && wifiClient.connected()) {
    wifiClient.write(reinterpret_cast<const uint8_t *>(output), length + 1);
  }
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
  if (bluetoothSerial.hasClient()) {
    bluetoothSerial.write(reinterpret_cast<const uint8_t *>(output), length + 1);
  }
#endif
}

void addCapabilities(JsonObject capabilities) {
  capabilities["telemetry"] = true;
  capabilities["calibration"] = true;
  capabilities["motionSmoothing"] = true;
  capabilities["gaitProfiles"] = true;
  capabilities["persistentProfiles"] = true;
  capabilities["persistentGaitProfiles"] = true;
  capabilities["manualControl"] = true;
  capabilities["receiverPassthrough"] = true;
  capabilities["droidVoice"] = DOMINO_AUDIO_ENABLED ? true : false;
  capabilities["personality"] = true;
  capabilities["face"] = true;
}

bool boundedManualAxis(JsonVariantConst source, float *value) {
  if (!value || !source.is<float>()) return false;
  const float candidate = source.as<float>();
  if (!isfinite(candidate) || candidate < -1.0f || candidate > 1.0f) return false;
  *value = candidate;
  return true;
}

bool constantTimeLinkKeyMatches(const char *candidate) {
  if (!candidate) return false;
  const size_t expectedLength = strlen(DOMINO_LIVE_LINK_KEY);
  const size_t candidateLength = strlen(candidate);
  size_t difference = expectedLength ^ candidateLength;
  const size_t comparedLength = expectedLength > candidateLength ? expectedLength : candidateLength;
  for (size_t index = 0; index < comparedLength; ++index) {
    const uint8_t expected = index < expectedLength ? DOMINO_LIVE_LINK_KEY[index] : 0;
    const uint8_t supplied = index < candidateLength ? candidate[index] : 0;
    difference |= expected ^ supplied;
  }
  return difference == 0;
}

bool transportAuthenticated(JsonObjectConst command, LiveTransport source) {
  if (source == LiveTransport::Usb) return true;
#if DOMINO_LIVE_WIFI_ENABLED
  if (source == LiveTransport::Wifi && !wifiAuthenticated) return false;
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
  if (source == LiveTransport::Bluetooth && !bluetoothAuthenticated) return false;
#endif
  return constantTimeLinkKeyMatches(command["linkKey"] | static_cast<const char *>(nullptr));
}

void sendHello(bool bestEffort = false) {
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-hello";
  document["robotId"] = "domino-esp32-quadruped";
  document["robotName"] = "Domino";
  document["firmwareVersion"] = "0.8.32";
  document["board"] = DOMINO_BOARD_NAME;
  document["robotState"] = stateName();
  addCalibrationOrigin(document["calibration"].to<JsonObject>());
  if (state == LiveRobotState::Fault && faultReason[0]) document["faultReason"] = faultReason;
  document["wirelessAuth"] = "psk-v1";
  addCapabilities(document["capabilities"].to<JsonObject>());
  addGaitProfile(document["gaitProfile"].to<JsonObject>(), gaitProfile());
  writeDocument(document, bestEffort);
}

void addBody(JsonObject body, const LiveRobotPoseSnapshot &pose) {
  body["rollDeg"] = pose.rollDeg;
  body["pitchDeg"] = pose.pitchDeg;
  body["yawDeg"] = pose.yawDeg;
  body["heightMm"] = pose.heightMm;
}

void sendTelemetry(uint32_t now) {
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-telemetry";
  document["robotState"] = stateName();
  document["robotTimeMs"] = now;
  // Capabilities and the active gait profile are stable session metadata and
  // travel in robot-hello. Repeating them in every sample saturated 115200
  // baud and starved the physical control loop.
  const PowerMonitorSample power = powerMonitorSample(now);
  if (power.valid) {
    JsonObject powerJson = document["power"].to<JsonObject>();
    powerJson["timestampMs"] = power.timestampMs;
    if (power.voltageValid) powerJson["voltageV"] = power.voltageV;
    if (power.currentValid) powerJson["currentA"] = roundf(power.currentA * 100.0f) / 100.0f;
    if (power.powerValid) powerJson["powerW"] = roundf(power.powerW * 10.0f) / 10.0f;
  }

  JsonObject expected = document["expected"].to<JsonObject>();
  expected["timestampMs"] = now;
  JsonArray servoAngles = expected["servoAngleDeg"].to<JsonArray>();
  const float *angles = commandedServoAnglesDeg();
  for (uint8_t channel = 0; channel < 16; ++channel) servoAngles.add(angles[channel]);
  // Electrical offsets align real servo horns with the CAD neutral. Drawing
  // those offsets as CAD motion distorts the LIVE skeleton. Send both bases
  // from the same command so browser drafts cannot redefine the active trim.
  JsonArray modelAngles = expected["modelServoAngleDeg"].to<JsonArray>();
  const float *model = commandedModelServoAnglesDeg();
  for (uint8_t channel = 0; channel < 16; ++channel) {
    modelAngles.add(roundf(model[channel] * 100.0f) / 100.0f);
  }
  // Angles and body pose drive the 10 Hz digital twin. Pulse routing and foot
  // targets change much less often, so publish them once per second and let
  // the companion retain the last detailed snapshot. This keeps the control
  // loop responsive even on USB-UART bridges with small hardware FIFOs.
  const bool includeDetails = lastDetailedTelemetryMs == 0 ||
      now - lastDetailedTelemetryMs >= 1000;
  if (includeDetails) {
    lastDetailedTelemetryMs = now;
    expected["detailsTimestampMs"] = now;
    JsonArray servoPulseUs = expected["servoPulseUs"].to<JsonArray>();
    JsonArray servoPhysicalChannel = expected["servoPhysicalChannel"].to<JsonArray>();
    const uint16_t *pulses = commandedServoPulseUs();
    const ServoCalibrationProfile &calibration = servoCalibrationProfile();
    for (uint8_t logicalChannel = 0; logicalChannel < 16; ++logicalChannel) {
      servoPulseUs.add(pulses[logicalChannel]);
      servoPhysicalChannel.add(
          servoCalibrationPhysicalChannel(calibration, logicalChannel));
    }
    JsonArray footTargets = expected["footTargetMm"].to<JsonArray>();
    for (uint8_t leg = 0; leg < 4; ++leg) {
      JsonArray target = footTargets.add<JsonArray>();
      for (uint8_t axis = 0; axis < 3; ++axis) target.add(expectedFootTargetsMm[leg][axis]);
    }
  }
  addBody(expected["body"].to<JsonObject>(), expectedPose);

  if (imuSampleFresh(now)) {
    const ImuBodyAxes gravity =
        imuToBody(gImuState.ax_g_filt, gImuState.ay_g_filt, gImuState.az_g_filt);
    const float gx = gravity.forward;
    const float gy = gravity.left;
    const float gz = gravity.up;
    JsonObject measured = document["measured"].to<JsonObject>();
    measured["timestampMs"] = now;
    JsonObject body = measured["body"].to<JsonObject>();
    body["rollDeg"] = atan2f(gy, gz) * 180.0f / PI;
    body["pitchDeg"] = atan2f(-gx, sqrtf(gy * gy + gz * gz)) * 180.0f / PI;
    body["yawDeg"] = gImuState.yaw_deg;
  }

  // The IMU measures body attitude, not servo positions. Until joint encoders
  // exist this remains diagnostics rather than a fabricated measured skeleton.
  JsonObject diagnostics = document["diagnostics"].to<JsonObject>();
  diagnostics["robotState"] = stateName();
  if (state == LiveRobotState::Fault && faultReason[0]) diagnostics["faultReason"] = faultReason;
  diagnostics["outputsEnabled"] = servoOutputsEnabled();
  diagnostics["benchMode"] = benchMode;
  // Left out of the once-a-second detailed line, which is already close to the
  // 4 KB TX ring; a line that does not fit is skipped whole.
  if (servoPowerStatus && !includeDetails) diagnostics["servoPower"] = servoPowerStatus;
#if DOMINO_DEPTH_ENABLED
  if (!includeDetails) {
    const DepthReport depth = depthSensorReport(now);
    JsonObject report = diagnostics["depth"].to<JsonObject>();
    report["state"] = depth.state;
    report["restarts"] = depth.restarts;
    report["frames"] = depth.frames;
    if (depth.fresh) {
      report["zones"] = depth.validZones;
      report["nearestMm"] = depth.nearestMm;
    }
  }
#endif
  diagnostics["imuOnline"] = imuSampleFresh(now);
  if (gImuState.has_sample) diagnostics["imuSampleAgeMs"] = imuSampleAgeMs(now);
  diagnostics["imuConsecutiveErrors"] = imuConsecutiveErrorCount();
  diagnostics["imuAxG"] = gImuState.ax_g_filt;
  diagnostics["imuAyG"] = gImuState.ay_g_filt;
  diagnostics["imuAzG"] = gImuState.az_g_filt;
  diagnostics["imuYawRateDps"] = gImuState.yaw_rate_dps;
  diagnostics["servoLimitClipCount"] = servoSafetyClipCount();
  diagnostics["jointFeedbackAvailable"] = false;
  const LiveManualControlSnapshot &manual = manualGuard.snapshot();
  diagnostics["manualAuthorityActive"] = manualGuard.authorityActive();
  diagnostics["manualOverrideActive"] = manual.active;
  diagnostics["manualDeadman"] = manual.deadman;
  diagnostics["manualFrameAgeMs"] = manualGuard.frameAgeMs(now);
  diagnostics["manualLeaseRemainingMs"] = manualGuard.leaseRemainingMs(now);
  diagnostics["powerMonitorOnline"] = power.online;
  diagnostics["powerSampleValid"] = power.valid;
  diagnostics["uptimeMs"] = now;
  diagnostics["bootId"] = bootId;
  diagnostics["resetReason"] = static_cast<int>(esp_reset_reason());
  diagnostics["maximumLoopGapMs"] = maximumLoopGapMs;
  const LoopDiagnosticsSnapshot loopStages = loopDiagnosticsSnapshot();
  diagnostics["priorResetStage"] = loopStages.priorResetStage;
  diagnostics["lastSlowStage"] = loopStages.lastSlowStage;
  diagnostics["lastSlowStageUs"] = loopStages.lastSlowStageUs;
  diagnostics["lastSlowStageAtMs"] = loopStages.lastSlowStageAtMs;
  diagnostics["slowStageCount"] = loopStages.slowStageCount;
  diagnostics["maxCrsfStageUs"] = loopStages.maxCrsfUs;
  diagnostics["maxCrsfStageAtMs"] = loopStages.maxCrsfAtMs;
  diagnostics["maxImuStageUs"] = loopStages.maxImuUs;
  diagnostics["maxImuStageAtMs"] = loopStages.maxImuAtMs;
  diagnostics["maxLiveStageUs"] = loopStages.maxLiveUs;
  diagnostics["maxControlStageUs"] = loopStages.maxControlUs;
  diagnostics["maxServoWriteUs"] = loopStages.maxServoWriteUs;
  // Compact numeric records keep all 16 RTC blackbox events inside the
  // non-blocking USB telemetry budget. Format: sequence, boot, ms, kind,
  // stage, value, auxiliary value.
  JsonArray blackboxEvents = diagnostics["blackboxEvents"].to<JsonArray>();
  const BlackboxSnapshot blackbox = loopBlackboxSnapshot();
  for (uint8_t index = 0; index < blackbox.count; ++index) {
    const BlackboxEvent &event = blackbox.events[index];
    JsonArray record = blackboxEvents.add<JsonArray>();
    record.add(event.sequence);
    record.add(event.bootSequence);
    record.add(event.atMs);
    record.add(event.kind);
    record.add(event.stage);
    record.add(event.value);
    record.add(event.aux);
  }
  diagnostics["imuI2cErrors"] = imuI2cErrorCount();
  diagnostics["imuLastErrorAtMs"] = imuLastErrorAtMs();
  diagnostics["imuLastRequestBytes"] = imuLastRequestBytes();
  diagnostics["imuLastRequestUs"] = imuLastRequestUs();
  diagnostics["imuLastFailedRequestBytes"] = imuLastFailedRequestBytes();
  diagnostics["imuLastFailedRequestUs"] = imuLastFailedRequestUs();
  diagnostics["imuMaxRequestUs"] = imuMaxRequestUs();
  diagnostics["imuOnline"] = gImuState.online;
  diagnostics["imuQuarantined"] = imuQuarantined();
  diagnostics["imuReinits"] = imuReinitCount();
  diagnostics["imuOwnBus"] = imuOwnBus();
  diagnostics["imuAddress"] = imuAddress();
  // Times the shared I2C bus was found stuck (SDA held low) and freed.
  diagnostics["i2cBusRecoveries"] = i2cBusRecoveryCount();
  diagnostics["i2cBusFailedRecoveries"] = i2cBusFailedRecoveryCount();
  diagnostics["i2cBusLastRecoveryMs"] = i2cBusLastRecoveryMs();
  diagnostics["telemetryTxSkipped"] = telemetryTxSkipped;
  diagnostics["bodyMode"] = controlBodyMode;
  diagnostics["motionInputAwaitingCenter"] = controlAwaitingStickCenter;
  diagnostics["legIkFailures"] = legIkFailureCount();
  diagnostics["radioControlEnabled"] = liveRobotEndpointAllowsRadioControl();
  diagnostics["crsfAcceptedFrames"] = crsfAcceptedFrameCount();
  diagnostics["crsfCrcErrors"] = crsfCrcErrorCount();
  diagnostics["crsfUartOverflows"] = crsfUartOverflowCount();
  diagnostics["crsfBudgetHits"] = crsfReceiveBudgetHitCount();
  diagnostics["crsfLastBudgetHitAtMs"] = crsfLastBudgetHitAtMs();
  diagnostics["crsfPendingBytes"] = crsfPendingBytes();
  diagnostics["crsfMaxPendingBytes"] = crsfMaxPendingBytes();
  diagnostics["crsfLastPassBytes"] = crsfLastPassBytes();
  diagnostics["crsfBacklogDrops"] = crsfBacklogDropCount();
  diagnostics["crsfBacklogDroppedBytes"] = crsfBacklogDroppedBytes();
  diagnostics["esp32LoopHz"] = measuredLoopRateHz;
  diagnostics["controllerHz"] = crsfPacketRateHz();
  if (crsfHasReceivedFrame() && now >= lastCrsfMs) {
    diagnostics["commandLatencyMs"] = now - lastCrsfMs;
  }

  const CrsfLinkStatistics link = crsfLinkStatistics();
  JsonObject controller = document["controller"].to<JsonObject>();
  controller["source"] = "boxer-elrs";
  controller["frameTimestampMs"] = lastCrsfMs;
  controller["packetRateHz"] = crsfPacketRateHz();
  controller["frameLossCount"] = 0;
  controller["failsafe"] = !crsfLinkAlive(now);
  controller["failsafeCount"] = 0;
  controller["linkQualityPercent"] = link.valid ? link.linkQualityPercent : 0;
  controller["rssi1Dbm"] = link.valid ? link.rssi1Dbm : -127;
  controller["rssi2Dbm"] = link.valid ? link.rssi2Dbm : -127;
  controller["snrDb"] = link.valid ? link.snrDb : -128;
  controller["rfMode"] = link.valid ? String(link.rfMode) : "unknown";
  controller["txPowerMw"] = link.valid ? txPowerMw(link.txPowerCode) : 0;
  controller["activeAntenna"] = link.valid ? link.activeAntenna + 1 : 0;
  JsonArray channels = controller["channelsUs"].to<JsonArray>();
  for (uint8_t channel = 0; channel < 16; ++channel) channels.add(ch_us[channel]);

  // Learned policy ("simulation mode", SB fully down).
  {
    const PolicyStatus &ps = policyStatus();
    uint32_t inferLastUs = 0, inferMaxUs = 0, steps = 0;
    bool latched = false;
    dominoPolicyTelemetry(&inferLastUs, &inferMaxUs, &steps, &latched);
    JsonObject policy = document["policy"].to<JsonObject>();
    policy["installed"] = ps.available;
    policy["id"] = policyId();
    policy["run"] = policyRunName();
    policy["iteration"] = policyIteration();
    policy["selfTestOk"] = ps.selfTestOk;
    policy["selfTestError"] = ps.selfTestMaxError;
    policy["active"] = ps.active;
    policy["requested"] = ch_us[SB_CH_INDEX] >= SB_POLICY_ON_US;
    policy["sbUs"] = ch_us[SB_CH_INDEX];
    policy["fault"] = policyFaultName(ps.fault);
    policy["faultLatched"] = latched;
    policy["steps"] = steps;
    policy["inferUs"] = inferLastUs;
    policy["inferMaxUs"] = inferMaxUs;
    policy["tiltDeg"] = ps.tiltDeg;
    JsonArray gravity = policy["gravity"].to<JsonArray>();
    for (int i = 0; i < 3; ++i) gravity.add(ps.gravity[i]);
    JsonArray action = policy["action"].to<JsonArray>();
    for (int i = 0; i < 12; ++i) action.add(ps.lastAction[i]);
  }
  writeDocument(document, true);
}

void acknowledge(const char *kind, const char *action, const char *requestId,
                 bool accepted, const char *reason = nullptr) {
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-ack";
  document["kind"] = kind;
  document["action"] = action;
  document["requestId"] = requestId;
  document["accepted"] = accepted;
  document["robotState"] = stateName();
  if (reason) document["reason"] = reason;
  else if (state == LiveRobotState::Fault && faultReason[0]) document["reason"] = faultReason;
  writeDocument(document);
}

void acknowledgeCalibration(const char *action, const char *requestId, bool accepted,
                            const char *reason = nullptr, bool persisted = false,
                            bool includeProfile = false, bool includeSmoothing = false) {
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-ack";
  document["kind"] = "calibration";
  document["action"] = action;
  document["requestId"] = requestId;
  document["accepted"] = accepted;
  document["robotState"] = stateName();
  document["benchMode"] = benchMode;
  document["supportsSafeJog"] = true;
  document["maxSpeedDegPerSec"] = kCalibrationMaxSpeedDegPerSec;
  document["persisted"] = persisted;
  if (reason) document["reason"] = reason;
  if (includeProfile) {
    addCalibrationProfile(document["profile"].to<JsonObject>(), servoCalibrationProfile());
    addCalibrationOrigin(document["origin"].to<JsonObject>());
  }
  if (includeSmoothing) addMotionSmoothingSettings(
      document["smoothing"].to<JsonObject>(), motionSmoothingSettings());
  writeDocument(document);
}

void acknowledgeGait(const char *action, const char *requestId, bool accepted,
                     const char *reason = nullptr, bool includeProfile = true) {
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-ack";
  document["kind"] = "gait";
  document["action"] = action;
  document["requestId"] = requestId;
  document["accepted"] = accepted;
  document["robotState"] = stateName();
  document["persisted"] = accepted;
  document["rollbackAvailable"] = gaitRollbackAvailable;
  if (reason) document["reason"] = reason;
  if (includeProfile) addGaitProfile(document["profile"].to<JsonObject>(), gaitProfile());
  writeDocument(document);
}

void disableOutputs(Adafruit_PWMServoDriver &driver, LiveRobotState nextState) {
  radioControlEnabled = false;
  benchMode = false;
  calibrationLease.revoke();
  calibrationJogActive = false;
  calibrationChannelActive = false;
  setServoOutputsEnabled(driver, false);
  manualGuard.revoke();
  state = nextState;
}

// True while the radio/LIVE pose is walking or moving into or out of a walk.
// Matches BodyMode in main.cpp (BODY_GAIT = 4, BODY_CAREFUL = 5, BODY_TRANSITION = 6,
// BODY_POLICY = 7).
bool robotWalking() {
  return controlBodyMode == 4 || controlBodyMode == 5 || controlBodyMode == 6 ||
         controlBodyMode == 7;
}

// Ends a calibration bench session without latching radio control off.
// Firmware <= 0.8.21 used disableOutputs() here, which left radioControlEnabled
// false: after calibration the dog stayed limp and ignored the radio (stand,
// walk) until a reboot or LIVE arm, so it looked as if the saved calibration was
// lost. Returning to radio control is exactly what boot does: the control loop
// re-enables outputs on its next tick and drives the radio-selected pose through
// the active (saved) profile. LIVE disarm, E-stop, watchdog and faults still
// latch radio control off through disableOutputs(); a calibration session only
// ends in the disarmed state, so it never clears one of those latches.
void endCalibrationSession(Adafruit_PWMServoDriver &driver) {
  disableOutputs(driver, state);
  radioControlEnabled = state == LiveRobotState::Disarmed;
}

void handleReceiverPassthrough(JsonObjectConst command, JsonObjectConst payload,
                               LiveTransport source, Adafruit_PWMServoDriver &driver) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (strcmp(action, "enter") || source != LiveTransport::Usb ||
      strcmp(payload["confirm"] | "", "RECEIVER_FLASH")) {
    acknowledge("receiver-passthrough", action, requestId, false,
                "USB entry with RECEIVER_FLASH confirmation is required.");
    return;
  }
  if (state != LiveRobotState::Disarmed || benchMode) {
    acknowledge("receiver-passthrough", action, requestId, false,
                "Disarm the robot and exit calibration mode first.");
    return;
  }
  disableOutputs(driver, LiveRobotState::Disarmed);
  acknowledge("receiver-passthrough", action, requestId, true);
  receiverPassthroughPending = true;
}

void updatePowerFault(Adafruit_PWMServoDriver &driver, uint32_t now) {
  const PowerMonitorSample power = powerMonitorSample(now);
  if (!powerFaultGuard.observe(now, state == LiveRobotState::Armed,
                               power.voltageValid, power.voltageV)) return;
  snprintf(faultReason, sizeof(faultReason),
           "Battery %.2f V remained below %.2f V for at least %lu ms.",
           powerFaultGuard.tripVoltageV(), kPowerCriticalVoltageV,
           static_cast<unsigned long>(kLowVoltageFaultHoldMs));
  disableOutputs(driver, LiveRobotState::Fault);
}

bool controllerSafeToArm(uint32_t now) {
  const CrsfLinkStatistics link = crsfLinkStatistics();
  return crsfLinkAlive(now) && link.valid && now - link.timestampMs <= kLinkStatsFreshMs &&
         link.linkQualityPercent >= 50 && link.rssi1Dbm >= -105;
}

void handleSafety(JsonObjectConst command, JsonObjectConst payload,
                  Adafruit_PWMServoDriver &driver, uint32_t now) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (!strcmp(action, "request-state")) {
    acknowledge("safety", action, requestId, true);
  } else if (!strcmp(action, "arm")) {
    if (state != LiveRobotState::Disarmed) {
      acknowledge("safety", action, requestId, false, "Robot must be disarmed.");
    } else if (benchMode) {
      acknowledge("safety", action, requestId, false, "Exit calibration bench mode before arming.");
    } else if (!controllerSafeToArm(now) || ch_us[SA_CH_INDEX] > SA_OFF_THRESHOLD_US) {
      acknowledge("safety", action, requestId, false, "Fresh safe Boxer/ELRS link and SA-low are required.");
    } else {
      state = LiveRobotState::Armed;
      radioControlEnabled = true;
      lastHeartbeatMs = now;
      haveHeartbeatSequence = false;
      setServoOutputsEnabled(driver, true);
      acknowledge("safety", action, requestId, true);
    }
  } else if (!strcmp(action, "disarm")) {
    if (state == LiveRobotState::Estopped) {
      acknowledge("safety", action, requestId, false, "E-stop is latched until the ESP32 is physically reset.");
    } else if (state == LiveRobotState::Fault) {
      acknowledge("safety", action, requestId, false,
                  "Fault is latched. Correct the cause and use ACKNOWLEDGE FAULT.");
    } else {
      disableOutputs(driver, LiveRobotState::Disarmed);
      acknowledge("safety", action, requestId, true);
    }
  } else if (!strcmp(action, "estop")) {
    disableOutputs(driver, LiveRobotState::Estopped);
    acknowledge("safety", action, requestId, true);
  } else if (!strcmp(action, "reset-estop")) {
    acknowledge("safety", action, requestId, false, "E-stop is latched until the ESP32 is physically reset.");
  } else if (!strcmp(action, "acknowledge-fault")) {
    if (state != LiveRobotState::Fault) {
      acknowledge("safety", action, requestId, false, "Robot is not in the fault state.");
    } else if (powerFaultGuard.latched()) {
      const PowerMonitorSample power = powerMonitorSample(now);
      if (!powerFaultGuard.canAcknowledge(power.voltageValid, power.voltageV)) {
        if (!power.valid) {
          acknowledge("safety", action, requestId, false,
                      "Fresh power telemetry is required before clearing the low-voltage fault.");
        } else {
          char reason[96] = {};
          snprintf(reason, sizeof(reason),
                   "Battery is %.2f V; recover to at least %.2f V before acknowledging.",
                   power.voltageV, kPowerFaultRecoveryVoltageV);
          acknowledge("safety", action, requestId, false, reason);
        }
      } else {
        powerFaultGuard.acknowledge(power.voltageValid, power.voltageV);
        faultReason[0] = '\0';
        disableOutputs(driver, LiveRobotState::Disarmed);
        acknowledge("safety", action, requestId, true);
      }
    } else {
      acknowledge("safety", action, requestId, false,
                  "The active fault has no verified recovery condition.");
    }
  } else {
    acknowledge("safety", action, requestId, false, "Unsupported safety action.");
  }
  (void)payload;
}

void handleHeartbeat(JsonObjectConst command, uint32_t now) {
  const uint32_t sequence = command["sequence"] | 0;
  if (state != LiveRobotState::Armed || (haveHeartbeatSequence && sequence <= lastHeartbeatSequence)) return;
  lastHeartbeatSequence = sequence;
  haveHeartbeatSequence = true;
  lastHeartbeatMs = now;
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-safety-heartbeat-ack";
  document["sequence"] = sequence;
  document["robotState"] = stateName();
  document["watchdogRemainingMs"] = kWatchdogMs;
  writeDocument(document);
}

void handleCalibration(JsonObjectConst command, JsonObjectConst payload,
                       Adafruit_PWMServoDriver &driver, uint32_t now) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (state != LiveRobotState::Disarmed) {
    acknowledgeCalibration(action, requestId, false, "Calibration requires disarmed state.");
    return;
  }
  if (!strcmp(action, "request-profile")) {
    // Read the active NVS-backed profile without entering bench mode or
    // enabling any servo output. Browser drafts can differ from this profile.
    acknowledgeCalibration(action, requestId, true, nullptr, false, true);
    return;
  }
  if (!strcmp(action, "request-smoothing")) {
    acknowledgeCalibration(action, requestId, true, nullptr, false, false, true);
    return;
  }
  if (!strcmp(action, "save-smoothing")) {
    MotionSmoothingSettings candidate{};
    float steerBlend = rightStickSteerBlend();
    // Firmware <= 0.8.23 also required every servo output off, which a powered
    // robot under radio control never has, so smoothing could never be saved.
    // The ramp rates only shape how fast the pose follows the sticks, so a
    // standing robot can take new ones; refuse only during a jog session or a walk.
    if (benchMode || robotWalking()) {
      acknowledgeCalibration(action, requestId, false, benchMode
          ? "End the calibration jog session before saving smoothing."
          : "Stop walking first: set the walk switch to stand, then save smoothing.");
    } else if (!parseMotionSmoothingSettings(payload["smoothing"].as<JsonObjectConst>(),
                                             &candidate) ||
               !parseRightStickSteerBlend(payload["smoothing"].as<JsonObjectConst>(), &steerBlend)) {
      acknowledgeCalibration(action, requestId, false, "Smoothing settings are outside safe bounds.");
    } else if (payload["baseUpdatedAt"].isNull() ||
               payload["baseUpdatedAt"].as<uint64_t>() != motionSmoothingSettings().updatedAt ||
               candidate.updatedAt <= motionSmoothingSettings().updatedAt) {
      acknowledgeCalibration(action, requestId, false,
                             "Robot smoothing changed. Read the active settings before saving.");
    } else if (!persistMotionSmoothingSettings(candidate, steerBlend)) {
      acknowledgeCalibration(action, requestId, false, "NVS verification failed; previous smoothing remains active.");
    } else {
      acknowledgeCalibration(action, requestId, true, nullptr, true);
    }
    return;
  }
  if (!strcmp(action, "enter")) {
    // Radio control can leave live PWM outputs while the robot is disarmed.
    // Start calibration with every channel off; only an explicit jog writes
    // the selected physical output.
    disableOutputs(driver, LiveRobotState::Disarmed);
    radioControlEnabled = false;
    benchMode = true;
    calibrationLease.refresh(now);
    setServoOutputsEnabled(driver, true);
    acknowledgeCalibration(action, requestId, true);
    return;
  }
  if (!strcmp(action, "exit")) {
    endCalibrationSession(driver);
    acknowledgeCalibration(action, requestId, true);
    return;
  }
  // Saving only writes flash (every output is turned off first), so it does not
  // need bench mode. Requiring it let a broken bench handshake make a calibration
  // impossible to persist. Jogging and keepalives still require bench mode.
  if (!benchMode && strcmp(action, "save-profile")) {
    acknowledgeCalibration(action, requestId, false, "Bench mode has not been acknowledged.");
    return;
  }
  if (!strcmp(action, "keepalive")) {
    calibrationLease.refresh(now);
    return;
  }
  if (!strcmp(action, "jog")) {
    const int channel = payload["selectedChannel"] | -1;
    const int physicalChannel = payload["physicalChannel"] | -1;
    const float jog = payload["jogOffsetDeg"] | 99.0f;
    const float target = payload["targetServoDeg"] | NAN;
    const bool drivenChannel = channel >= 0 && channel < 16 &&
        findServoCalibrationJoint(servoCalibrationProfile(), static_cast<uint8_t>(channel)) != nullptr;
    const bool validPhysicalChannel = physicalChannel >= 0 && physicalChannel < 16;
    const bool targetBounded = drivenChannel && isfinite(target) &&
        fabsf(target - servoCalibrationNeutralDeg(static_cast<uint8_t>(channel))) <= 40.0f;
    if (!drivenChannel || !validPhysicalChannel ||
        !isfinite(jog) || fabsf(jog) > kCalibrationJogLimitDeg || !targetBounded) {
      acknowledgeCalibration(action, requestId, false, "Jog exceeds channel or +/-10 degree safety bounds.");
      return;
    }
    if (calibrationChannelActive &&
        calibrationPhysicalChannel != static_cast<uint8_t>(physicalChannel)) {
      disableServoOutputPhysicalChannel(driver, calibrationPhysicalChannel);
    }
    calibrationChannel = static_cast<uint8_t>(channel);
    calibrationPhysicalChannel = static_cast<uint8_t>(physicalChannel);
    calibrationChannelActive = true;
    calibrationCurrentDeg = commandedServoAnglesDeg()[calibrationChannel];
    calibrationTargetDeg = target;
    calibrationUpdatedMs = now;
    calibrationJogActive = true;
    calibrationLease.refresh(now);
    acknowledgeCalibration(action, requestId, true);
  } else if (!strcmp(action, "save-profile")) {
    ServoCalibrationProfile profile{};
    if (!parseCalibrationProfile(payload["profile"].as<JsonObjectConst>(), &profile)) {
      acknowledgeCalibration(action, requestId, false, "Profile must contain exactly 12 unique, bounded Domino joints.");
    } else if (payload["baseSavedAt"].isNull() ||
               payload["baseSavedAt"].as<uint64_t>() != servoCalibrationProfile().savedAt ||
               profile.savedAt <= servoCalibrationProfile().savedAt) {
      // A Studio version with an old browser draft must read the active robot
      // profile first. An upload never authorizes replacing its saved centers.
      acknowledgeCalibration(action, requestId, false,
                             "Robot calibration changed. Reload its active profile before saving.");
    } else {
      // A channel-map change is applied only with every PCA9685 output fully
      // off, and it ends a bench session (re-enter before any further jog).
      // Trim, direction and limit changes keep the bench session open so the
      // owner can save one joint and carry on with the next. Outside bench
      // mode the outputs blink off and radio control re-drives the pose with
      // the new profile on its next tick instead of leaving the dog limp.
      bool channelMapChanged = false;
      for (const ServoCalibrationJoint &joint : profile.joints) {
        if (servoCalibrationPhysicalChannel(servoCalibrationProfile(), joint.logicalChannel) !=
            joint.channel) channelMapChanged = true;
      }
      if (!benchMode) setServoOutputsEnabled(driver, false);
      else if (channelMapChanged) endCalibrationSession(driver);
      if (!persistCalibrationProfile(profile)) {
        acknowledgeCalibration(action, requestId, false, "NVS verification failed; previous calibration remains active.");
      } else {
        // Keep the persistence acknowledgement compact and deterministic on
        // USB-UART links. The checksum-verified write above is the evidence;
        // echoing the whole profile here previously delayed or lost the ACK.
        acknowledgeCalibration(action, requestId, true, nullptr, true, false);
      }
    }
  } else {
    acknowledgeCalibration(action, requestId, false, "Unsupported calibration action.");
  }
}

void handleManualAuthority(JsonObjectConst command, JsonObjectConst payload, uint32_t now) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (!strcmp(action, "request-authority")) {
    const char *token = command["authorityToken"] | "";
    const uint32_t leaseMs = command["leaseMs"] | 0;
    const bool safetyContract = payload["safety"]["requiresArmed"] == true &&
        payload["safety"]["requiresDeadman"] == true &&
        payload["safety"]["neutralOnRelease"] == true &&
        (payload["safety"]["commandTimeoutMs"] | 0) == DOMINO_MANUAL_TIMEOUT_MS;
    if (state != LiveRobotState::Armed || !controllerSafeToArm(now)) {
      acknowledge("manual-authority", action, requestId, false,
                  "Armed state and a fresh healthy Boxer/ELRS link are required.");
    } else if (manualGuard.authorityActive()) {
      acknowledge("manual-authority", action, requestId, false,
                  "Another manual-control lease is already active.");
    } else if (!safetyContract || !manualGuard.grant(token, leaseMs, now)) {
      acknowledge("manual-authority", action, requestId, false,
                  "Invalid authority token, lease, or safety contract.");
    } else {
      acknowledge("manual-authority", action, requestId, true);
    }
    return;
  }
  if (!strcmp(action, "release-authority")) {
    if (!manualGuard.release(payload["authorityToken"] | "")) {
      acknowledge("manual-authority", action, requestId, false,
                  "Authority token does not match the active lease.");
    } else {
      acknowledge("manual-authority", action, requestId, true);
    }
    return;
  }
  acknowledge("manual-authority", action, requestId, false,
              "Unsupported manual-authority action.");
}

void handleManualControl(JsonObjectConst command, uint32_t now) {
  // A companion-generated neutral command intentionally needs no token. It is
  // a one-way fail-safe used on browser disconnect, deadman release and lease
  // teardown; accepting it can only reduce motion.
  const bool neutral = command["neutral"] == true && command["deadman"] == false;
  if (neutral) {
    manualGuard.acceptNeutral(now);
    return;
  }
  const char *token = command["authorityToken"] | "";
  const uint32_t sequence = command["sequence"] | 0;
  const uint32_t timeoutMs = command["timeoutMs"] | 0;
  const char *mode = command["mode"] | "";
  if (command["deadman"] != true) return;
  LiveManualMode parsedMode = LiveManualMode::Stand;
  if (!strcmp(mode, "stand")) parsedMode = LiveManualMode::Stand;
  else if (!strcmp(mode, "careful")) parsedMode = LiveManualMode::Careful;
  else if (!strcmp(mode, "trot")) parsedMode = LiveManualMode::Trot;
  else return;
  JsonObjectConst axes = command["axes"].as<JsonObjectConst>();
  float forward = 0.0f;
  float turn = 0.0f;
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  float bodyX = 0.0f;
  float bodyY = 0.0f;
  float height = 0.0f;
  if (state != LiveRobotState::Armed || !controllerSafeToArm(now) ||
      !boundedManualAxis(axes["forward"], &forward) ||
      !boundedManualAxis(axes["turn"], &turn) ||
      !boundedManualAxis(axes["roll"], &roll) ||
      !boundedManualAxis(axes["pitch"], &pitch) ||
      !boundedManualAxis(axes["yaw"], &yaw) ||
      !boundedManualAxis(axes["bodyX"], &bodyX) ||
      !boundedManualAxis(axes["bodyY"], &bodyY) ||
      !boundedManualAxis(axes["height"], &height)) return;
  manualGuard.acceptFrame(token, sequence, now, parsedMode, forward, turn, roll,
                          pitch, yaw, bodyX, bodyY, height, timeoutMs);
}

void updateManualControl(uint32_t now) {
  manualGuard.tick(now, state == LiveRobotState::Armed && controllerSafeToArm(now));
}

void handleGait(JsonObjectConst command, JsonObjectConst payload) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (!strcmp(action, "request-profile")) {
    acknowledgeGait(action, requestId, true);
    return;
  }
  // The gait profile is only read while walking or moving into a walk, so a
  // standing or stowed robot can take a new one safely. Firmware <= 0.8.22 also
  // required every servo output off, which is never true for a powered robot
  // under radio control, so every apply from Studio was refused.
  if (state != LiveRobotState::Disarmed || benchMode) {
    acknowledgeGait(action, requestId, false,
                    "Gait changes need the robot disarmed and no calibration jog session.");
    return;
  }
  if (robotWalking()) {
    acknowledgeGait(action, requestId, false,
                    "Stop walking first: set the walk switch to stand, then apply the gait.");
    return;
  }
  if (!strcmp(action, "apply-profile")) {
    if (payload["safety"]["requiresDisarmed"] != true ||
        payload["safety"]["twoStageApply"] != true) {
      acknowledgeGait(action, requestId, false, "Required two-stage safety acknowledgement is missing.");
      return;
    }
    GaitProfile profile{};
    if (!parseGaitProfile(payload["profile"].as<JsonObjectConst>(), &profile)) {
      acknowledgeGait(action, requestId, false,
                      "Profile schema or one of the thirteen bounded gait settings is invalid.");
    } else if (!persistGaitProfile(profile)) {
      acknowledgeGait(action, requestId, false,
                      "NVS verification failed; the previous gait remains active.");
    } else {
      acknowledgeGait(action, requestId, true);
    }
  } else if (!strcmp(action, "revert-profile")) {
    if (!revertGaitProfile()) {
      acknowledgeGait(action, requestId, false, "No verified previous gait profile is available.");
    } else {
      acknowledgeGait(action, requestId, true);
    }
  } else {
    acknowledgeGait(action, requestId, false, "Unsupported gait action.");
  }
}

// Droid voice. {kind:"voice", action:"play", payload:{emote:"hello"}} queues an emote;
// {action:"volume", payload:{percent:0..100}} sets the software volume. Allowed in any
// robot state: sound moves nothing.
void handleVoice(JsonObjectConst command, JsonObjectConst payload) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (!DOMINO_AUDIO_ENABLED) {
    acknowledge("voice", action, requestId, false, "This firmware was built without the droid voice.");
  } else if (!strcmp(action, "play")) {
    const bool queued = droidVoicePlayByName(payload["emote"] | "");
    acknowledge("voice", action, requestId, queued, queued ? nullptr : "Unknown emote, or four are already waiting.");
  } else if (!strcmp(action, "volume")) {
    const int percent = payload["percent"] | -1;
    if (percent < 0 || percent > 100) {
      acknowledge("voice", action, requestId, false, "Volume must be 0 to 100.");
    } else {
      droidVoiceSetVolume(static_cast<uint8_t>(percent));
      acknowledge("voice", action, requestId, true);
    }
  } else {
    acknowledge("voice", action, requestId, false, "Unknown voice action.");
  }
}

// Emotes & sounds (Studio LIVE / EMOTES). Settings are behaviour only, so they
// may be read and saved in any robot state. A preview moves the antennas and
// nudges the ride height, so it needs the robot standing under radio control.
void addPersonalitySettings(JsonObject out, const PersonalitySettings &s) {
  out["enabled"] = s.enabled;
  out["soundEnabled"] = s.soundEnabled;
  out["volumePercent"] = s.volumePercent;
  out["idleChatter"] = s.idleChatter == PersonalityChatter::Off ? "off"
                       : s.idleChatter == PersonalityChatter::Normal ? "normal" : "rare";
  out["emoteChannel"] = s.emoteChannel;
  out["fixedEmote"] = s.fixedEmote < 0 ? "random" : personalityEmoteName(static_cast<uint8_t>(s.fixedEmote));
}

bool parsePersonalitySettings(JsonObjectConst in, PersonalitySettings *s) {
  if (in.isNull() || !in["enabled"].is<bool>() || !in["soundEnabled"].is<bool>() ||
      !in["volumePercent"].is<int>() || !in["emoteChannel"].is<int>()) return false;
  PersonalitySettings out;
  out.enabled = in["enabled"];
  out.soundEnabled = in["soundEnabled"];
  const int volume = in["volumePercent"];
  const int channel = in["emoteChannel"];
  if (volume < 0 || volume > 100 || !personalityEmoteChannelUsable(channel)) return false;
  out.volumePercent = static_cast<uint8_t>(volume);
  out.emoteChannel = static_cast<uint8_t>(channel);
  const char *chatter = in["idleChatter"] | "rare";
  if (!strcmp(chatter, "off")) out.idleChatter = PersonalityChatter::Off;
  else if (!strcmp(chatter, "rare")) out.idleChatter = PersonalityChatter::Rare;
  else if (!strcmp(chatter, "normal")) out.idleChatter = PersonalityChatter::Normal;
  else return false;
  const char *fixed = in["fixedEmote"] | "random";
  if (!strcmp(fixed, "random")) out.fixedEmote = -1;
  else {
    const int index = personalityEmoteIndex(fixed);
    if (index < 0) return false;
    out.fixedEmote = static_cast<int8_t>(index);
  }
  *s = out;
  return validatePersonalitySettings(out);
}

void acknowledgePersonality(const char *action, const char *requestId, bool accepted,
                            const char *reason = nullptr, bool persisted = false) {
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-ack";
  document["kind"] = "personality";
  document["action"] = action;
  document["requestId"] = requestId;
  document["accepted"] = accepted;
  document["robotState"] = stateName();
  document["persisted"] = persisted;
  document["storedOnRobot"] = personalityPersisted();
  document["audio"] = DOMINO_AUDIO_ENABLED ? true : false;
  document["antennas"] = DOMINO_ANTENNAS_ENABLED ? true : false;
  JsonArray emotes = document["emotes"].to<JsonArray>();
  for (uint8_t i = 0; i < kPersonalityEmoteCount; ++i) emotes.add(personalityEmoteName(i));
  addPersonalitySettings(document["settings"].to<JsonObject>(), personalitySettings());
  if (reason) document["reason"] = reason;
  writeDocument(document);
}

void handlePersonality(JsonObjectConst command, JsonObjectConst payload) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (!strcmp(action, "request-settings")) {
    acknowledgePersonality(action, requestId, true);
  } else if (!strcmp(action, "apply-settings")) {
    PersonalitySettings settings;
    if (!parsePersonalitySettings(payload["settings"].as<JsonObjectConst>(), &settings)) {
      acknowledgePersonality(action, requestId, false, "Emote settings are missing or out of range.");
      return;
    }
    bool persisted = false;
    if (!setPersonalitySettings(settings, true, &persisted)) {
      acknowledgePersonality(action, requestId, false,
                             "Applied, but saving to the robot's flash failed; it will revert after a restart.");
    } else {
      acknowledgePersonality(action, requestId, true, nullptr, persisted);
    }
  } else if (!strcmp(action, "preview-emote")) {
    const char *name = payload["emote"] | "";
    const int index = !strcmp(name, "random") ? -1 : personalityEmoteIndex(name);
    if (index < 0 && strcmp(name, "random")) {
      acknowledgePersonality(action, requestId, false, "Unknown emote.");
    } else if (!personalitySettings().enabled) {
      acknowledgePersonality(action, requestId, false, "Emotes & sounds are turned off.");
    } else if (!personalityRobotUpright()) {
      acknowledgePersonality(action, requestId, false, "Domino is lying down. Stand it up to play an emote.");
    } else if (!personalityPlayEmote(index, millis())) {
      acknowledgePersonality(action, requestId, false, "Another emote is still playing.");
    } else {
      acknowledgePersonality(action, requestId, true);
    }
  } else {
    acknowledgePersonality(action, requestId, false, "Unsupported emote action.");
  }
}

// OLED eyes (Studio LIVE / SCREENS). Settings are display only, so they may be
// read and saved in any robot state.
const char *faceModeLabel(FaceMode m) {
  return m == FaceMode::Telemetry ? "telemetry" : m == FaceMode::Off ? "off" : "eyes";
}

void addFaceSettings(JsonObject out, const FaceSettings &s) {
  out["mode"] = faceModeLabel(s.mode);
  out["style"] = faceStyleName(s.style);
  out["glow"] = s.glow;
  out["brightness"] = s.brightness;
  out["batteryEye"] = s.batteryEye ? "right" : "left";
  out["lowBatteryPercent"] = s.lowBatteryPercent;
  out["reminderMinutes"] = s.reminderMinutes;
  out["blink"] = s.blink;
  out["sleepWhenLying"] = s.sleepWhenLying;
  out["followSticks"] = s.followSticks;
  out["emoteEyes"] = s.emoteEyes;
}

bool parseFaceSettings(JsonObjectConst in, FaceSettings *s) {
  if (in.isNull()) return false;
  FaceSettings out;
  const char *mode = in["mode"] | "";
  if (!strcmp(mode, "eyes")) out.mode = FaceMode::Eyes;
  else if (!strcmp(mode, "telemetry")) out.mode = FaceMode::Telemetry;
  else if (!strcmp(mode, "off")) out.mode = FaceMode::Off;
  else return false;
  const int style = faceStyleIndex(in["style"] | "");
  if (style < 0) return false;
  out.style = static_cast<FaceStyle>(style);
  const char *eye = in["batteryEye"] | "";
  if (!strcmp(eye, "left")) out.batteryEye = 0;
  else if (!strcmp(eye, "right")) out.batteryEye = 1;
  else return false;
  for (const char *key : {"glow", "blink", "sleepWhenLying", "followSticks", "emoteEyes"}) {
    if (!in[key].is<bool>()) return false;
  }
  for (const char *key : {"brightness", "lowBatteryPercent", "reminderMinutes"}) {
    if (!in[key].is<int>()) return false;
  }
  const int brightness = in["brightness"], low = in["lowBatteryPercent"], minutes = in["reminderMinutes"];
  if (brightness < 0 || brightness > 100 || low < 0 || low > 50 || minutes < 0 || minutes > 60) return false;
  out.glow = in["glow"];
  out.blink = in["blink"];
  out.sleepWhenLying = in["sleepWhenLying"];
  out.followSticks = in["followSticks"];
  out.emoteEyes = in["emoteEyes"];
  out.brightness = static_cast<uint8_t>(brightness);
  out.lowBatteryPercent = static_cast<uint8_t>(low);
  out.reminderMinutes = static_cast<uint8_t>(minutes);
  *s = out;
  return validateFaceSettings(out);
}

void acknowledgeFace(const char *action, const char *requestId, bool accepted,
                     const char *reason = nullptr, bool persisted = false) {
  JsonDocument document;
  document["protocol"] = kProtocol;
  document["type"] = "robot-ack";
  document["kind"] = "face";
  document["action"] = action;
  document["requestId"] = requestId;
  document["accepted"] = accepted;
  document["robotState"] = stateName();
  document["persisted"] = persisted;
  document["storedOnRobot"] = facePersisted();
  document["screensBuilt"] = DOMINO_FACE_ENABLED ? true : false;
  JsonArray online = document["screensOnline"].to<JsonArray>();
  online.add(faceScreenOnline(0));
  online.add(faceScreenOnline(1));
  document["batteryPercent"] = faceBatteryPercent(millis());
  addFaceSettings(document["settings"].to<JsonObject>(), faceSettings());
  if (reason) document["reason"] = reason;
  writeDocument(document);
}

void handleFace(JsonObjectConst command, JsonObjectConst payload) {
  const char *action = command["action"] | "";
  const char *requestId = command["requestId"] | "";
  if (!strcmp(action, "request-settings")) {
    acknowledgeFace(action, requestId, true);
  } else if (!strcmp(action, "apply-settings")) {
    FaceSettings settings;
    if (!parseFaceSettings(payload["settings"].as<JsonObjectConst>(), &settings)) {
      acknowledgeFace(action, requestId, false, "Screen settings are missing or out of range.");
      return;
    }
    bool persisted = false;
    if (!setFaceSettings(settings, true, &persisted)) {
      acknowledgeFace(action, requestId, false,
                      "Applied, but saving to the robot's flash failed; it will revert after a restart.");
    } else {
      acknowledgeFace(action, requestId, true, nullptr, persisted);
    }
  } else if (!strcmp(action, "show-battery")) {
    faceShowBattery(millis(), 5000);
    acknowledgeFace(action, requestId, true);
  } else {
    acknowledgeFace(action, requestId, false, "Unsupported screen action.");
  }
}

void handleCommand(const String &line, LiveTransport source,
                   Adafruit_PWMServoDriver &driver, uint32_t now) {
  JsonDocument document;
  if (deserializeJson(document, line) != DeserializationError::Ok) return;
  JsonObjectConst command = document.as<JsonObjectConst>();
  if (strcmp(command["protocol"] | "", kProtocol)) return;
  if (!strcmp(command["type"] | "", "companion-auth")) {
    const bool authenticated = source != LiveTransport::Usb &&
        constantTimeLinkKeyMatches(command["linkKey"] | static_cast<const char *>(nullptr));
#if DOMINO_LIVE_WIFI_ENABLED
    if (source == LiveTransport::Wifi) wifiAuthenticated = authenticated;
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
    if (source == LiveTransport::Bluetooth) bluetoothAuthenticated = authenticated;
#endif
    if (authenticated) sendHello();
    return;
  }
  if (strcmp(command["type"] | "", "companion-command")) return;
  if (!transportAuthenticated(command, source)) return;
  const char *kind = command["kind"] | "";
  const char *action = command["action"] | "";
  const bool emergencyEstop = !strcmp(kind, "safety") && !strcmp(action, "estop");
  if (!emergencyEstop) {
    if (commandOwner == LiveTransport::None) commandOwner = source;
    if (commandOwner != source) return;
    lastOwnerCommandMs = now;
  }
  JsonObjectConst payload = command["payload"].as<JsonObjectConst>();
  if (!strcmp(kind, "safety")) handleSafety(command, payload, driver, now);
  else if (!strcmp(kind, "safety-heartbeat")) handleHeartbeat(command, now);
  else if (!strcmp(kind, "manual-authority")) handleManualAuthority(command, payload, now);
  else if (!strcmp(kind, "manual-control")) handleManualControl(command, now);
  else if (!strcmp(kind, "calibration")) handleCalibration(command, payload, driver, now);
  else if (!strcmp(kind, "gait")) handleGait(command, payload);
  else if (!strcmp(kind, "voice")) handleVoice(command, payload);
  else if (!strcmp(kind, "personality")) handlePersonality(command, payload);
  else if (!strcmp(kind, "face")) handleFace(command, payload);
  else if (!strcmp(kind, "receiver-passthrough"))
    handleReceiverPassthrough(command, payload, source, driver);
  else if (command["requestId"].is<const char*>())
    acknowledge(kind, command["action"] | "", command["requestId"], false, "Capability is not implemented by this firmware.");
}

void readTransport(Stream &stream, String &line, LiveTransport source,
                   Adafruit_PWMServoDriver &driver, uint32_t now) {
  // Profile commands span multiple loops. Bound RX work so an incoming burst
  // cannot monopolize the same loop that reads the radio and moves the legs.
  size_t remaining = 512;
  while (remaining-- > 0 && stream.available()) {
    const char next = static_cast<char>(stream.read());
    if (next == '\n') {
      if (line.length()) handleCommand(line, source, driver, now);
      line = "";
    } else if (next != '\r') {
      if (line.length() < 8192) line += next;
      else line = "";
    }
  }
}

bool ownerConnected() {
  if (commandOwner == LiveTransport::Usb || commandOwner == LiveTransport::None) return true;
#if DOMINO_LIVE_WIFI_ENABLED
  if (commandOwner == LiveTransport::Wifi) return wifiClient && wifiClient.connected();
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
  if (commandOwner == LiveTransport::Bluetooth) return bluetoothSerial.hasClient();
#endif
  return false;
}

void updateWirelessTransports(Adafruit_PWMServoDriver &driver, uint32_t now) {
#if DOMINO_LIVE_WIFI_ENABLED
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiServerStarted) {
      wifiServer.begin();
      wifiServer.setNoDelay(true);
      wifiServerStarted = true;
      Serial.printf("LIVE Wi-Fi ready at %s:%u\n",
                    WiFi.localIP().toString().c_str(), DOMINO_LIVE_WIFI_PORT);
    }
    WiFiClient candidate = wifiServer.available();
    if (candidate) {
      if (!wifiClient || !wifiClient.connected()) {
        wifiClient = candidate;
        wifiClient.setNoDelay(true);
        wifiInputLine = "";
        wifiAuthenticated = false;
        wifiAcceptedMs = now;
        sendHello();
      } else {
        candidate.stop();
      }
    }
    if (wifiClient && wifiClient.connected()) {
      readTransport(wifiClient, wifiInputLine, LiveTransport::Wifi, driver, now);
      if (!wifiAuthenticated && now - wifiAcceptedMs > kWirelessAuthenticationMs) {
        wifiClient.stop();
      }
    }
  }
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
  const bool bluetoothHasClient = bluetoothSerial.hasClient();
  if (bluetoothHasClient && !bluetoothHadClient) {
    bluetoothAuthenticated = false;
    bluetoothAcceptedMs = now;
    sendHello();
  }
  if (bluetoothHasClient) {
    readTransport(bluetoothSerial, bluetoothInputLine, LiveTransport::Bluetooth, driver, now);
    if (!bluetoothAuthenticated && now - bluetoothAcceptedMs > kWirelessAuthenticationMs) {
      bluetoothSerial.disconnect();
    }
  }
  if (!bluetoothHasClient) bluetoothAuthenticated = false;
  bluetoothHadClient = bluetoothHasClient;
#endif

  if (!ownerConnected()) {
    if (state == LiveRobotState::Armed) disableOutputs(driver, LiveRobotState::Watchdog);
    else if (benchMode) endCalibrationSession(driver);
    commandOwner = LiveTransport::None;
  } else if (commandOwner != LiveTransport::None && state != LiveRobotState::Armed && !benchMode &&
             now - lastOwnerCommandMs > kTransportOwnerIdleMs) {
    commandOwner = LiveTransport::None;
  }
}

void updateCalibrationJog(Adafruit_PWMServoDriver &driver, uint32_t now) {
  if (!calibrationJogActive || !benchMode || state != LiveRobotState::Disarmed) return;
  const float step = kCalibrationMaxSpeedDegPerSec * static_cast<float>(now - calibrationUpdatedMs) / 1000.0f;
  calibrationUpdatedMs = now;
  const float error = calibrationTargetDeg - calibrationCurrentDeg;
  if (fabsf(error) <= step) {
    calibrationCurrentDeg = calibrationTargetDeg;
    calibrationJogActive = false;
  } else {
    calibrationCurrentDeg += error > 0 ? step : -step;
  }
  commandCalibrationServoAngle(
      driver, calibrationChannel, calibrationPhysicalChannel, calibrationCurrentDeg);
}
}  // namespace

void liveRobotEndpointBegin(Adafruit_PWMServoDriver &driver) {
  bootId = esp_random();
  radioControlEnabled = true;
  setServoOutputsEnabled(driver, false);
  if (!loadCalibrationProfile()) setServoCalibrationProfile(defaultServoCalibrationProfile());
  Serial.printf("Calibration source: %s (%s)\n", calibrationSourceName(calibrationSource),
                calibrationLoadDetail);
  if (!loadMotionSmoothingSettings()) setMotionSmoothingSettings(defaultMotionSmoothingSettings());
  if (!loadGaitProfile()) setGaitProfile(defaultGaitProfile());
  powerMonitorBegin();
  loopRateWindowStartedMs = millis();
  loopRateIterations = 0;
  measuredLoopRateHz = 0.0f;
  // Match the hardware UART RX ring. Calibration and gait profile commands
  // are intentionally bounded below 4 KB but exceed the String's old 1 KB
  // reservation, which made long commands vulnerable to truncation.
  usbInputLine.reserve(4096);
#if DOMINO_LIVE_WIFI_ENABLED
  wifiInputLine.reserve(1024);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DOMINO_LIVE_WIFI_HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.begin(DOMINO_LIVE_WIFI_SSID, DOMINO_LIVE_WIFI_PASSWORD);
#endif
#if DOMINO_LIVE_BLUETOOTH_ENABLED
  bluetoothInputLine.reserve(1024);
  if (bluetoothSerial.begin(DOMINO_LIVE_BLUETOOTH_NAME) &&
      bluetoothSerial.setPin(DOMINO_LIVE_BLUETOOTH_PIN)) {
    Serial.printf("LIVE Bluetooth SPP ready as %s (PIN enabled).\n", DOMINO_LIVE_BLUETOOTH_NAME);
  } else {
    Serial.println("LIVE Bluetooth failed to start securely; USB recovery remains available.");
  }
#endif
  sendHello();
}

void liveRobotEndpointLoop(uint32_t now, Adafruit_PWMServoDriver &driver) {
  if (previousLoopMs != 0) {
    const uint32_t gap = now - previousLoopMs;
    if (gap > maximumLoopGapMs) maximumLoopGapMs = gap;
  }
  previousLoopMs = now;
  loopRateIterations += 1;
  const uint32_t loopWindowElapsedMs = now - loopRateWindowStartedMs;
  if (loopWindowElapsedMs >= 1000) {
    measuredLoopRateHz = static_cast<float>(loopRateIterations) * 1000.0f /
                         static_cast<float>(loopWindowElapsedMs);
    loopRateIterations = 0;
    loopRateWindowStartedMs = now;
  }
  // USB-UART hardware cannot report a removed cable. Expire bench permission
  // before reading queued commands so a late keepalive cannot revive it.
  if (calibrationLease.expired(now)) {
    if (state == LiveRobotState::Armed) disableOutputs(driver, LiveRobotState::Watchdog);
    else endCalibrationSession(driver);
    commandOwner = LiveTransport::None;
  }
  readTransport(Serial, usbInputLine, LiveTransport::Usb, driver, now);
  if (receiverPassthroughPending) {
    // Finish the JSON acknowledgement before raw binary traffic takes over.
    Serial.flush();
    Serial2.end();
    Serial2.setRxBufferSize(4096);
    Serial2.begin(kReceiverPassthroughBaud, SERIAL_8N1, RX_PIN, TX_PIN);
    Serial.updateBaudRate(kReceiverPassthroughBaud);
    receiverPassthroughPending = false;
    receiverPassthroughActive = true;
    return;
  }
  updateWirelessTransports(driver, now);
  updateCalibrationJog(driver, now);
  updateManualControl(now);
  powerMonitorUpdate(now);
  updatePowerFault(driver, now);
  if (state == LiveRobotState::Armed &&
      (now - lastHeartbeatMs > kWatchdogMs || !controllerSafeToArm(now))) {
    disableOutputs(driver, LiveRobotState::Watchdog);
  }
  if (now - lastTelemetryMs >= kTelemetryIntervalMs) {
    lastTelemetryMs = now;
    sendTelemetry(now);
  }
  if (now - lastHelloMs >= kHelloIntervalMs) {
    lastHelloMs = now;
    sendHello(true);
  }
}

bool liveRobotEndpointReceiverPassthroughActive() { return receiverPassthroughActive; }

void liveRobotEndpointReceiverPassthroughLoop() {
  // Stay outside CRSF decoding, telemetry, logging, IMU and gait control. The
  // receiver's ESP8285 bootloader sees the PC's raw serial stream unchanged.
  while (Serial.available() > 0 && Serial2.availableForWrite() > 0)
    Serial2.write(static_cast<uint8_t>(Serial.read()));
  while (Serial2.available() > 0 && Serial.availableForWrite() > 0)
    Serial.write(static_cast<uint8_t>(Serial2.read()));
}

void liveRobotEndpointSetExpectedPose(const LiveRobotPoseSnapshot &pose) { expectedPose = pose; }

void liveRobotEndpointSetControlState(uint8_t bodyMode, bool awaitingStickCenter) {
  controlBodyMode = bodyMode;
  controlAwaitingStickCenter = awaitingStickCenter;
}

void liveRobotEndpointSetExpectedFootTarget(uint8_t legIndex, float xMm, float yMm, float zMm) {
  if (legIndex >= 4) return;
  expectedFootTargetsMm[legIndex][0] = xMm;
  expectedFootTargetsMm[legIndex][1] = yMm;
  expectedFootTargetsMm[legIndex][2] = zMm;
}
void liveRobotEndpointSetServoPower(const char *status) { servoPowerStatus = status; }

LiveRobotState liveRobotEndpointState() { return state; }
bool liveRobotEndpointAllowsLocomotion() { return state == LiveRobotState::Armed; }
bool liveRobotEndpointAllowsRadioControl() {
  return radioControlEnabled && !benchMode &&
      state != LiveRobotState::Estopped && state != LiveRobotState::Fault &&
      state != LiveRobotState::Watchdog;
}
bool liveRobotEndpointCalibrationOwnsOutputs() { return benchMode; }
LiveManualControlSnapshot liveRobotEndpointManualControl() { return manualGuard.snapshot(); }
