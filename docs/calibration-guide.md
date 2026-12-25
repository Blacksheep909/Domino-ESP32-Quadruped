# Calibration reference

Use [DQ-05 Calibration and First Power-Up (PDF)](guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf) for the illustrated Studio calibration workflow, leg and IMU direction checks, and commissioning.

## Firmware and Studio behavior

Logical joint identity and physical PCA9685 channel are separate. All 12 assignments must be unique. Channel and direction changes require confirmation. During a supported-robot jog session, only one output is energized at a time at 5 degrees/s. Removing support acknowledgement, leaving the page, unplugging USB or losing the two-second keepalive ends jogging and returns control to the radio-selected pose using the saved profile.

Only **SAVE TO ROBOT** changes the profile used at boot and in every radio or LIVE mode. Studio preserves unsaved changes locally; importing a profile does not activate it. Firmware requires the last read profile's `savedAt` revision on each write and rejects stale drafts. Successful saves are verified by readback. Normal firmware upload preserves NVS; full-chip erase does not. Export a profile before erasing or replacing the ESP32.

Legacy profile schema v1 imports with the default wiring map and is rewritten as schema v2. The electrical midpoint of each 270-degree servo is 135 degrees; prefer mechanical horn centering over extreme trims.

## Where is the robot's profile coming from? (firmware 0.8.19 and later)

The profile is stored in the ESP32's flash (NVS namespace `domino-cal`) as an
explicit, little-endian, checksummed 212-byte record (`active2`) instead of a
raw C struct dump, so a compiler or struct change can no longer make a saved
profile unreadable. Each save first keeps the profile being replaced as
`backup2`, then writes and read-back-verifies the new record. At boot the
firmware tries `active2`, then `backup2`, then the older raw blob (`active`,
read-only, migrated on the next save). Defaults are used only when nothing
usable exists, and the reason is reported.

The robot reports the source in `robot-hello` (`calibration`) and with every
profile readback (`origin`). Studio shows a banner on the Calibration page:

| Source | Meaning |
| --- | --- |
| `nvs` | Normal: the current saved record. |
| `nvs-backup` | The newest record was unreadable; the previous profile is in use. Review and save to refresh it. |
| `nvs-legacy` | Profile saved by firmware 0.8.18 or earlier. Save once to upgrade the format. |
| `default-empty` | Nothing was ever saved (first boot, or flash erased). The robot runs the **built-in baseline** (see below). |
| `default-fallback` | Something was stored but could not be read. The robot runs the **built-in baseline**. The `detail` field names the reason (for example `active2:bad-checksum`). |

### The built-in baseline (firmware 0.8.20 and later)

The profile the firmware and Studio fall back to has every trim at zero and the
servo directions of the standard build: the left hips (CH0 and CH14) are
inverted, because their servos are mounted the other way round. A plain CAD
default does not invert them, which breaks roll and tilt.

Trims depend on how each servo horn sits on its spline, so they are different on
every robot and are never built in. Set them with the calibration page and save
them to the robot. Firmware 0.8.20 to 0.8.31 had the trims of one robot built in;
firmware 0.8.32 removed them. A robot
with a saved calibration keeps it.

**Restore defaults** in Studio restores this baseline. The two tables
(`kBaselineOffsetDeg` and `kBaselineDirection` in `src/servo_calibration.cpp`,
and `DOMINO_BASELINE_CALIBRATION` in `live-calibration-state.js`) must stay
identical; a test enforces it.

### Save behavior

A save requires a connected, disarmed robot with fresh telemetry; it briefly disables outputs, then resumes the radio pose. When the robot falls back to defaults, Studio preserves the last healthy profile as unsaved changes for review rather than overwriting it. For firmware older than 0.8.21, saving requires bench mode.
