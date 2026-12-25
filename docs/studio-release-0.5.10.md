## Domino Quadruped Studio 0.5.10 (firmware 0.8.32)

This release goes with **PCB V1.2B**: new board files, new build guides, final v9 CAD, and firmware that controls the servo relay. **It changes how the robot starts and what wiring it expects, so read "Before you flash".**

> **Status:** design-checked and tested in simulation, not yet bench-tested. Test with the robot on a stand, from a current-limited bench supply. DQ-05 has the first-use checks to finish before you connect a battery.

### Downloads
| File | For |
| --- | --- |
| `Domino-Quadruped-Studio-0.5.10-Windows-x64.exe` or `.zip` | Studio for Windows, 64-bit. Not signed |
| `Domino-Quadruped-Studio-0.5.10-macOS-arm64.dmg` or `.zip` | Studio for Macs with Apple silicon. Not notarized: [first start](quadruped-studio.md#macos-apple-silicon) |
| `Domino-Quadruped-Studio-0.5.10-Linux-x86_64.AppImage` or `.tar.gz` | Studio for Linux, 64-bit. New: [how to run it](quadruped-studio.md#linux-x86_64) |
| `Domino-Manual-Pack-PCB-V1.2B.zip` | The five guides, the A2 wiring drawing and the lists. Each PDF is also there on its own |
| `Domino-PCB-V1.2B-Gerbers.zip`, `Domino-PCB-V1.2B-KiCad-Project.zip` | Order the board, or edit it |
| `Domino-CAD-v9-*` | STEP files and print files |
| `Domino-Firmware-0.8.32-PCB-V1.2B.zip` | Ready-made firmware images. Studio builds and loads the firmware itself, so most people do not need them |
| `SHA256SUMS.txt`, `release-manifest.json` | Checksums, and what each file was made from |

The `.yml` and `.blockmap` files are for the updater in Studio.

### Which firmware
| Your board | Build |
| --- | --- |
| PCB V1.2B | `esp32dev`. This is what UPLOAD FW in Studio installs |
| PCB V1.2B with eyes and antennas | `esp32dev-face` |
| PCB V1.2B with depth sensor, for tests | `esp32dev-depth` |
| PCB V1.1B, with the wires and resistors of its own guide | `legacy-v11b`. The same firmware, which reports the older board name |

### Before you flash
- **Servo relay.** GPIO27 now controls the KY-019 relay. The legs have no power at boot. With the radio on and the robot lying down, move switch SA up, then down to power them (CH5 low, then high). A robot without a relay keeps its servos powered all the time and is not supported by this build.
- **Amplifier.** DIN moved from GPIO27 to **GPIO23**. GPIO27 is wired to the relay on the board. On PCB V1.2B the AMP plug has the right pin.
- **Battery voltage.** The firmware expects 8:1. Resistor R3 on PCB V1.2B does this. Without it the reading is 1.6 times too high, and the low-battery warning comes too late.
- **Motion sensor.** The default direction is now the head mount: X arrow forward, chip side to the robot's left. For an older mount set `DOMINO_IMU_MOUNT_HEAD` to 0 and check the direction in Studio.
- **Calibration.** The built-in trims are now zero. Earlier versions had the trims of one robot built in. If you never saved a calibration to your robot, calibrate it before you let it stand. A saved calibration is kept.

### PCB V1.2B and build guides
- The [board files](../hardware/pcb/domino-quadruped-pcb-v1.2b): KiCad project, Gerbers, parts list, connector map and limits. Order it with 2 oz copper.
- Five [build guides](guides/README.md), DQ-01 to DQ-05, with a wiring drawing on one A2 page, a [shopping list](guides/Domino-Shopping-List-PCB-V1.2B.csv) and a [cost overview](cost-overview.md).
- There are two converters only: 6.5 V for the leg servos, and 5 V for everything else. The separate 5 V regulator for the head is gone. Test the 5 V regulator under load (DQ-03) before you fit fuse F2. You choose the 19 mm power switch: contacts rated for 15 A or more at 16.8 V DC.

### CAD v9
- The battery holders sit 4.5 mm further forward on the rails. In the CAD, a hip servo at 30 degrees now clears the holder by 1.7 mm; before it was 0.8 mm. Move your holder and add a 1 mm strip in front of it. Nothing has to be reprinted.
- One battery, in the rear or in the front. The front place needs an XT60 extension.
- The supply tray is gone.

### Changed
- The relay is off at boot. It opens again on a hard stop, on a lost connection once the robot has lowered, or if the firmware hangs for 5 seconds.
- The compiler refuses pin conflicts, and refuses a build without relay control.
- ACS712-30A current reading, power-switch light and battery-low warning.
- The emote switch is on CH9. CH8 is the tilt switch.
- Studio shows only the controls the connected firmware has, and its local server accepts connections only from this computer.
- The default build is now for PCB V1.2B.

### Older versions
PCB V1.1B and the older CAD stay available in the [PCB archive](../hardware/pcb/archive) and the [CAD archive](../cad/step/archive).
