# Domino PCB V1.2B, layout 2

> **UNBUILT PROTOTYPE, for review only. NOT supported and NOT qualified.** No board has been made, powered or measured. It is not a replacement for V1.1B and not ready to order. Do not build a robot with it. The build guide covers only [V1.1B](../../domino-quadruped-pcb-v1.1b).

> **Firmware 0.8.31 and earlier does not run this board.** See [the list below](#firmware-0831-and-earlier-does-not-run-this-board).

![Top view of the board](previews/after-layout2-top.png)

| Look at | For |
| --- | --- |
| [docs/connector-map.md](docs/connector-map.md) | Every pin, and the rules for optional plugs |
| [docs/qualification-limits.md](docs/qualification-limits.md) | Limits, fit, and the checks still to do on real hardware |
| [docs/assembly.md](docs/assembly.md) | Build order for a first prototype |
| [docs/BOM.csv](docs/BOM.csv) | Parts |
| [`kicad/`](kicad/) | Editable project. Open `Domino_V1.2B_layout2.kicad_pro` |
| [`gerbers/`](gerbers/) | Gerber and drill files, for checking only. Designed for 2 layers, 1.6 mm, **2 oz copper** |
| [`previews/`](previews/) | Board pictures and the schematic as a PDF |

## Main differences from V1.1B

These are design changes, not proven improvements.

- Same 145 × 91 mm outline and the same 12 holes. The hand-soldered modules are placed differently: battery side on the left, signals on the right.
- Wide copper areas for the battery and servo current. In calculations at 8 A from the battery and 10 A to the servos, the power paths lose far less than on V1.1B. This has not been measured.
- The 5 V sonar signals are brought down to 3.3 V before they reach the ESP32.
- No motion sensor on the board. It has a plug for one in the head.
- Labelled plugs for a depth sensor, displays, an amplifier, antenna servos and foot switches.

## Firmware 0.8.31 and earlier does not run this board

Firmware 0.8.32 is being prepared with a test build for this board. On 25 December 2026 it was not released or on the main branch, and it has never run on this board.

| Part of the board | Problem with 0.8.31 and earlier |
| --- | --- |
| Servo relay on GPIO27 | The firmware never switches this pin on. The relay stays open and the servos get no power. [V1.1B](../../domino-quadruped-pcb-v1.1b/README.md#bring-up-notes) has the same relay connection. |
| Amplifier plug (DIN on GPIO23) | The firmware's optional sound setting uses GPIO27 for DIN. That is the relay pin here, so sound data would switch servo power on and off. **Do not turn on `DOMINO_AUDIO_ENABLED` with this board** unless DIN is set to 23. |
| Battery voltage | The divider is 8:1 and the firmware is set for 5:1. The voltage shown would be too low. It needs `DOMINO_VOLTAGE_DIVIDER_RATIO_MILLI=8000`. |
| Current sensor on GPIO39 | The firmware does not read it. |
| Motion sensor plug | The firmware expects the sensor in its V1.1B position. In the head it is turned, and the firmware does not support that. |

## What was checked on the computer

| Check | Result |
| --- | --- |
| Schematic rules (ERC) | 0 findings |
| Board rules (DRC), unconnected, match with the schematic | 0 / 0 / 0 |
| Separate audit of the Gerber and drill files against V1.1B and the schematic | 42 of 42 |
| Deliberate fault: receiver tracks removed | Found by DRC |

These use the rules saved in the project. They say nothing about heat, real current or how the modules fit.

The project files are in KiCad 9 format. The Gerbers were made with KiCad 10.99.0, a test build. ERC and DRC were run again in KiCad 10.0.9, with the same result. If the copper areas look wrong, press **B** in the board editor.
