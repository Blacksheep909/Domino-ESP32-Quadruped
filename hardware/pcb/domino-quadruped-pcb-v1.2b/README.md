# Domino PCB V1.2B

> Design-checked, not yet bench-tested. Make the first tests from a current-limited bench supply, and do the [first-use checks](docs/qualification-limits.md#checks-on-real-hardware) before you connect a battery.

![Top view of the board](previews/top.png)

| Look at | For |
| --- | --- |
| [DQ-03](../../../docs/guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf) | Building the board and wiring the robot, step by step |
| [docs/connector-map.md](docs/connector-map.md) | Every pin, and the rules for optional plugs |
| [docs/qualification-limits.md](docs/qualification-limits.md) | Limits, fit, and the checks still to do on real hardware |
| [docs/assembly.md](docs/assembly.md) | Build order in short |
| [docs/BOM.csv](docs/BOM.csv) | Parts on the board |
| [`gerbers/`](gerbers/) | Order the board from this zip: 2 layers, 1.6 mm, **2 oz copper** |
| [`kicad/`](kicad/) | Editable project. [Download the project (ZIP)](Domino-PCB-V1.2B-KiCad-Project.zip). Open `Domino_V1.2B.kicad_pro`. |
| [`previews/`](previews/) | Board pictures and the schematic as a PDF |

## Power

There are two step-down converters and no others.

| Supply | Made by | Feeds |
| --- | --- | --- |
| 6.5 V | SZBK07, from the battery | Leg servos through the relay, and the LM2596 |
| 5 V | LM2596, from the 6.5 V | ESP32, receiver, relay, power sensors. Through fuse F2 also the amplifier and the antenna servos |
| 3.3 V | The ESP32 board | Motion sensor, screens, depth sensor, servo driver logic |

5VA IN is the fused part of the 5 V. Wire it from the LM2596 OUT + pad through **fuse F2, 3 A**, to 5VA IN +, and from OUT - to 5VA IN -. **Never connect another regulator there.** Its output would work against the LM2596.

Load-test the LM2596 before you fit F2: it runs from 6.5 V, and its data sheet specifies 5 V from 7 V upwards. The numbers are in [docs/qualification-limits.md](docs/qualification-limits.md#the-5-v-supply).

## Firmware

Use [firmware 0.8.32](../../../firmware/0.8.32/). Firmware 0.8.31 and earlier does not run this board: it never switches the servo relay on.

| Build | For |
| --- | --- |
| `esp32dev` | V1.2B. This is what Domino Quadruped Studio loads |
| `esp32dev-face` | V1.2B with the eyes and antennas |
| `esp32dev-depth` | V1.2B with the depth sensor |
| `legacy-v11b` | V1.1B |

`legacy-v11b` uses the same pins and settings. It only reports the older board name.

> **Never load firmware 0.8.31 or earlier that was built with sound.** Its sound output is on the relay pin and would switch the servo power on and off.

## Main differences from V1.1B

- Same 145 × 91 mm outline and the same 12 holes. The modules are placed differently: battery side on the left, signals on the right.
- Wide copper areas for the battery and servo current.
- The 5 V sonar signals are brought down to 3.3 V before they reach the ESP32.
- The resistors for the battery and current readings are on the board. The reading is 8:1.
- No motion sensor on the board. It has a plug for the one in the head.
- Labelled plugs for a depth sensor, displays, an amplifier, antenna servos and foot switches.

## What was checked on the computer

| Check | Result |
| --- | --- |
| Schematic rules (ERC) | 0 findings |
| Board rules (DRC), unconnected, match with the schematic | 0 / 0 / 0 |
| Separate audit of the Gerber and drill files against V1.1B and the schematic | 42 of 42 |
| Gerbers against the last review version | Copper, mask, outline and drills identical. Only the printed text on the bottom changed |

These use the rules saved in the project. They say nothing about heat, real current or how the modules fit.

The project files are in KiCad 9 format. The Gerbers were made with KiCad 10.0.9. If the copper areas look wrong, press **B** in the board editor.
