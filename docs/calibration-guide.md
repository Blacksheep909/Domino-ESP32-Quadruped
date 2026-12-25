# Calibration Notes

> Work in progress: the LIVE wizard now provides the software workflow and
> persistent firmware profile, but physical limits still need to be measured on
> a supported robot with an E-stop in reach.

Calibration is critical on a servo quadruped. Small horn offsets or incorrect trim values can make multiple servos fight the linkage at the same time.

## LIVE Calibration Wizard

Open **LIVE -> Calibration** for the guided five-step workflow. The profile
stores four things for each stable logical joint:

- the physical PCA9685 output channel (0-15);
- neutral offset;
- normal or inverted direction;
- conservative logical minimum and maximum travel.

The logical joint and physical output are deliberately separate. For example,
`FR Upper` remains the same 3D/mechanical joint even if its cable is moved from
channel 4 to channel 6. This keeps its neutral and limits attached to the joint
while the firmware routes the final PWM pulse to the configured output.

Use **Edit channel map** from the Select Joint step. All 12 assignments must be
unique. The editor highlights duplicate outputs, then presents a second review
screen listing only the changed routes. Confirmation remains locked until the
user acknowledges that an incorrect route can energize a different actuator.

The channel map is safe to edit offline. Moving a real servo needs a **jog
session** (the firmware calls it bench mode): a connected, disarmed robot, the
"robot is supported" tick box, and the robot's acknowledgement. Only one output
is energized at a time, at 5°/s. Changing to another mapped output turns the
previous one fully off.

### What the robot runs, and what Studio shows

The robot's saved profile (in flash) is the only calibration it ever uses: at
power-up, in every radio mode (stow, stand, tilt, walk) and in LIVE. Studio
never changes it except through **SAVE TO ROBOT**.

On each connection Studio reads that profile and shows it. Any edit you make
(trim, direction, limits, wiring, an imported file) is an **unsaved change**:
the bar at the top of the page says how many joints differ from the robot, with
**SAVE TO ROBOT** and **DISCARD CHANGES** next to it. Unsaved changes are kept on
this PC between sessions so nothing is lost, but the robot does not run them. A
kept change that turns out to equal the robot's values is cleared automatically.

### Jogging (Studio 0.4.3, firmware 0.8.22)

1. Tick the safety box and press **START JOG SESSION**.
2. The selected joint first moves to its center (saved center plus any unsaved
   trim) at 5°/s. A long move here only means the leg was somewhere else, for
   example folded in stow; it is not lost calibration. Selecting another joint
   does the same for that joint.
3. Use the trim buttons. Clicks are never dropped: if one is still on its way,
   the newest target is sent as soon as the robot answers.
4. Press **SAVE TO ROBOT**. With firmware 0.8.22 the jog session stays open
   after a save (unless the channel map changed), so you can save joint by joint.

Ending the session (leaving the page, unticking the box, unplugging USB, or two
seconds without Studio's keepalive) hands the robot back to the radio. It
immediately takes the radio-selected pose with its **saved** profile. Firmware
0.8.21 and older left the outputs off and ignored the radio until a reboot,
which looked as if calibration had been lost.

Saving from the Review step without a jog session blinks the outputs off for one
control tick; the radio pose then continues with the new profile.

Before a profile can be sent, Studio must have read the current robot profile
in that session. Firmware 0.8.15 and later require the read profile's `savedAt`
revision on every write and reject a stale Studio draft. A successful save is
read back from the robot. Normal Studio firmware upload preserves the ESP32 NVS
partition; a full-chip erase does not. Export Robot Profile provides a portable
JSON backup before any full-chip erase or hardware replacement.

Browser calibration schema v1 files import as the default fixed wiring map and
are rewritten as schema v2. Older binary NVS blobs do not match the v2 record
size and safely fall back to the compiled wiring and calibration defaults.

## Servo Centering

The firmware treats 135 degrees as the electrical midpoint for the 270-degree servos.

Before installing horns:

1. Flash the firmware or a simple servo-centering sketch.
2. Command each servo to 135 degrees.
3. Install the horn as close as possible to mechanical neutral.
4. Prefer mechanical re-clocking before large software trims.

## Trim Values

Compiled fallback trim constants live in:

```text
src/leg_controller.h
```

Example:

```cpp
static constexpr float FR_HIP_TRIM_DEG = -45.0f;
```

The LIVE profile layers its validated offsets, direction, limits, and physical
channel routing over those fallbacks. It affects stand, stow, tilt, balance, and
gait. Tune in a neutral stand pose with tilt, balance, and gait disabled.

## Suggested Trim Order

1. Lift the robot on a stand.
2. Confirm the CRSF link is alive.
3. Enter stand mode.
4. Disable tilt, balance, and gait modes.
5. Center all transmitter sticks.
6. Adjust hip trims so the legs point symmetrically.
7. Adjust upper/lower trims so the body sits level.
8. Test stow.
9. Test stand again.
10. Repeat until transitions are smooth.

## Healthy Behavior

- Body is roughly level in stand.
- Front legs mirror each other.
- Rear legs mirror each other.
- Feet land in predictable positions.
- Stow transition does not kick the legs sideways.
- Tilt returns to neutral cleanly when released.

## Warning Signs

- A servo buzzes loudly at neutral.
- A linkage contacts a hard stop.
- One side needs much larger trims than the other.
- The body twists when entering stand.
- A foot moves sideways during stow.

If trims become extreme, stop and inspect horn clocking, servo orientation, channel mapping, and mechanical assembly before continuing.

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

### Before every save

The confirmation dialog compares your values with what the robot holds and
lists what the save changes. **Direction changes** (which flip a servo's turn
direction, and decide roll and tilt) and **output channel changes** are shown
in red and need a tick before the save is allowed; trims and limits save with
one click. If you see hip directions flipping that you did not mean to change,
cancel and import your last good profile instead.

**IMPORT FILE…** never changes the robot by itself: it loads the file as unsaved
changes and opens this dialog so you can save it or cancel.

### Saving without bench mode (firmware 0.8.21 and later)

A save only writes flash (the robot turns every output off first), so on firmware
0.8.21 and later it needs neither bench mode nor the "robot is supported" checkbox.
Older firmware still requires bench mode to save. If **SAVE TO ROBOT** is blocked,
the reason is shown inside the dialog and the button stays disabled until it clears
(for example: not connected, telemetry older than one second, robot not disarmed,
another request pending, or, on older firmware, bench mode not active).
When the robot is on defaults, Studio does **not** overwrite your last known
profile with them. It loads that profile (or the last one read from a healthy
robot) as unsaved changes: review it, then save it to the robot. The serial
console also prints `Calibration source: ...` at boot. The hip, upper and lower
trims in `src/leg_controller.h` are compiled in and apply under every profile.