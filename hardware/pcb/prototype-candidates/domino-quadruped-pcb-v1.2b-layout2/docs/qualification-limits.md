# Limits, and what only real hardware can settle

> **UNBUILT PROTOTYPE.** Everything here is calculated or checked on files. No board has been made or measured. See the [README](../README.md).

## Limits

| Item | Limit |
|---|---|
| Servo current | **10 A, set by the KY-019 relay contact.** Wider copper does not raise it |
| SZBK07 | 20 A is a seller claim, not verified |
| ACS712 module | 30 A type. Its terminals are the weak point |
| PCA9685 board | No current rating found for its terminal or thin copper |
| LM2596 5 V | About 1.2 A assumed at peak with PWR fully used. It has only 1.5 V between input and output, near its dropout |
| Accessories | Amplifier and antenna servos stay on the separate supply through 5VA IN. Never join 5VA to 5V |
| 3.3 V | Comes from the ESP32 board. Allow about 0.5 A for everything outside it |
| Fuse | **None on this board.** Fit one in the battery lead |
| Copper | Designed for **2 oz**. Temperature figures are for open air; a closed body runs hotter |

## Fit

Checked with module sizes and body meshes from a robot CAD version that is not in this repository. The supply tray in the table is part of that version.

| Check | Result |
|---|---|
| Overlap between parts, plugs and wire bends | None |
| Parts under a module | None |
| Least room below a plug with 25 mm for plug and bend | 8.7 mm, over the speaker saddle |
| Least room below the SZBK07 heatsinks | 7.5 mm, over the supply tray |
| USB plug to the side rail | Passes 5.5 mm below it |
| XT60 face to the rear end plate | 34.8 mm, less the mating plug and the bend of its wires |

These gaps are smaller than the uncertainty in the module sizes, so **print the board 1:1 and lay the real modules on it before a first prototype is ordered**:

| Gap | mm |
|---|---|
| C3 to SZBK07 heatsink | 0.3 |
| Voltage sensor to SZBK07 heatsink | 0.6 |
| Voltage sensor to PWR plug and R8 | 0.3 |
| Current sensor to SZBK07 | 1.0 |

The heatsink width (about 53 mm) was read from a photo of the built robot, not measured. The CAD model shows 45 mm. If C3 touches, leave its legs a little long and lean it away from the heatsink.

## Checks on real hardware

- [ ] Modules on a 1:1 print, then the print in the body with the battery plug, servo plugs and head cables.
- [ ] SZBK07 turned 180 degrees: its trimmers, switch and screws can still be reached, and its terminals match the + and - print.
- [ ] Resistance from SZBK07 IN- to OUT- with power off. The board keeps battery negative and ground apart, as on V1.1B.
- [ ] Before fitting modules: no short from any supply to ground, or from 5V to 5VA.
- [ ] First power from a current-limited supply with the ESP32 and servos unplugged: 6.5 V, then 5.0 V, then 5VA.
- [ ] ESP32 starts and uploads with each optional plug in use.
- [ ] Battery and current readings against a meter. Check the sign of the current: the sensor is turned compared with V1.1B.
- [ ] Both I2C buses find their devices with the real head cable.
- [ ] Load test in steps to the real servo current. Feel the relay, sensor terminals, PCA9685 terminal and switch.
- [ ] Wi-Fi range. The 5VA wires and two plugs now sit next to the ESP32 antenna.
