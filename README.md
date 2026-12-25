<h1 align="center">Domino Quadruped</h1>

<p align="center">
  <strong>A robot dog I designed and built from scratch.</strong><br>
  Carbon fibre, 3D printed parts and twelve servos, with a custom board and desktop app.
</p>

<p align="center">
  <img src="docs/images/domino-linkage-side.jpg" alt="Domino, a hand-built carbon-fibre and 3D-printed quadruped robot dog, standing on four legs" width="520">
</p>

<p align="center">
  <a href="#the-robot">The robot</a> ·
  <a href="#what-i-designed-and-built">What I built</a> ·
  <a href="#quadruped-studio-the-software-side">Software</a> ·
  <a href="docs/engineering-overview.md">Engineering overview</a> ·
  <a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/releases/latest"><strong>Download Studio</strong></a>
</p>

<table>
  <tr>
    <td width="33%"><img src="docs/images/domino-master.jpg" alt="Domino from the front-left, showing the printed frame, carbon rods and servo-driven leg linkage" width="100%"><br><sub><b>Front-left.</b> Printed chassis, carbon rods, 4-bar leg linkages.</sub></td>
    <td width="33%"><img src="docs/images/domino-electronics-cage.jpg" alt="Top-down view of Domino showing the custom green PCB inside the open electronics cage" width="100%"><br><sub><b>From above.</b> Electronics cage of the first robot, with its older board.</sub></td>
    <td width="33%"><img src="docs/images/robot-dog-v10-build.jpg" alt="Domino mid-build on a bed with its legs extended and the electronics powered on" width="100%"><br><sub><b>Mid-build.</b> Legs on, electronics powered up for the first time.</sub></td>
  </tr>
</table>

<sub>The photos show the first robot, before the new face, legs and PCB V1.2B.</sub>

## The robot

Domino is a robot dog with three powered joints in each leg. I built the frame from carbon fibre tubes and printed clamps. There’s no shell, so I can reach the wiring, replace a part or check a measurement without stripping the whole robot. It can stand, change its height, tilt and trot. I’m still tuning how it walks and balances.

| | |
| --- | --- |
| **Structure** | Carbon fibre tubes, printed joints and an open frame for the electronics |
| **Legs** | Three joints per leg, with a four-bar linkage and inverse kinematics based on the CAD |
| **Actuators** | Twelve 270° servos (40 kg-class shoulders, 30 kg-class leg drives) on a PCA9685 driver |
| **Brain** | ESP32 running PlatformIO / Arduino firmware |
| **Radio** | ExpressLRS receiver, with a hand-written CRSF parser on the ESP32 |
| **Power** | One 4S LiPo, two step-down converters (6.5 V for the servos, 5 V for the rest), voltage and current sensing, and a servo-power relay |
| **Electronics** | Custom PCB, V1.2B, with KiCad project and Gerbers |

## What I designed and built

<table>
  <tr>
    <td width="50%"><img src="docs/images/cad-v9-front.jpg" alt="CAD model of Domino from the front: frame, four leg linkages, eyes and antennas" width="100%"><br><sub><b>Mechanical design.</b> The full CAD model: frame, leg linkages and servo mounts. STEP, URDF and USD exports are included.</sub></td>
    <td width="50%"><img src="docs/images/domino-pcb-v1.2b.jpg" alt="Domino PCB V1.2B, the bare board" width="100%"><br><sub><b>Custom PCB V1.2B.</b> ESP32, servo driver, power converters, relay, current sensing and plugs for the head on one board.</sub></td>
  </tr>
</table>

- **Mechanics.** Carbon tubes carry the loads and printed joints hold everything together. See the [CAD design notes](docs/cad-design.md).
- **Electronics.** One board connects the controller, radio and servo driver. It also handles power distribution and sensing. See [electronics](docs/electronics.md) and the [PCB V1.2B files](hardware/pcb/domino-quadruped-pcb-v1.2b).
- **Firmware.** Per-leg kinematics for a custom linkage, a CRSF/ExpressLRS parser with link-loss handling, stand, stow, tilt and gait modes, per-servo safety limits, a watchdog and a power-fault guard. See the [engineering overview](docs/engineering-overview.md) and [control notes](docs/control-notes.md).
- **Calibration.** Every servo needs a centre, a direction and travel limits. The profile is stored in the robot's flash as a versioned, checksummed record with a backup, Studio reads it back after every save, and the robot reports where its profile came from so a robot running defaults is flagged immediately. See the [calibration guide](docs/calibration-guide.md).

### Generative knee bracket: stress analysis

<a href="cad/fea_generative_bracket"><img src="docs/images/fea-knee-bracket.png" alt="Von Mises stress plot of the generative knee bracket under the worst-case load" width="520"></a>

The knee bracket is a generative design printed in PETG. I checked it with a linear finite-element model using the pin loads Quadruped Studio computes for standing, crouch, extension and fore-aft pushes. The body turned out to be lightly loaded. The real limit is bearing stress at the 3 mm bolt holes, where a hand check gives a margin of roughly 2–7, depending on how well the two pad halves share the load. Impacts and fatigue are not modelled. See the [full analysis](cad/fea_generative_bracket) or [download the CAD](cad/README.md) for the full assembly and individual legs.

## Quadruped Studio: the software side

I built **Quadruped Studio** so I could see what the robot was doing and tune it without guessing. On Windows, Mac and Linux, Studio lets me run the firmware’s movement calculations against the CAD model before connecting to the robot for calibration, gait tuning, diagnostics and recording.

<p align="center">
  <img src="docs/images/studio-simulation-standing.jpg" alt="Domino standing on four feet in Quadruped Studio's Simulation workspace" width="820">
</p>

<table>
  <tr>
    <td width="50%"><img src="docs/images/virtual-lab-real-robot-workspace.png" alt="LIVE workspace comparing the digital twin with the physical robot" width="100%"><br><sub><b>LIVE.</b> Digital twin and physical-robot controls side by side.</sub></td>
    <td width="50%"><img src="docs/images/virtual-lab-live-calibration.png" alt="Five-step servo calibration wizard" width="100%"><br><sub><b>Calibration.</b> Offsets, directions, limits and channel routing, previewed on the CAD model.</sub></td>
  </tr>
</table>

<p><em>Screenshots show the simulation and demo data, not a live robot connection.</em></p>

- **Simulation:** firmware modes on the actual CAD and linkage geometry, driven by keyboard, gamepad or CRSF transmitter.
- **LIVE:** telemetry graphs, gait profiles, diagnostics and saved sessions with the physical robot.
- **Safety first:** one-servo limited jog behind a bench-mode handshake, hard limits, and a warning if the robot is running default calibration. An imported profile stays a draft until Studio reads it back from the robot.
- **Firmware in the loop:** build and flash from inside the app, plus a software-in-the-loop executable that runs the production firmware before any hardware does.

## What this project demonstrates

Mechanical design for a closed-linkage leg, PCB design, embedded C++ firmware on the ESP32, an RF control protocol parser (CRSF), power and servo safety, calibration and persistence design, kinematics, and a full desktop engineering tool in JavaScript with automated tests for the app and firmware.

## Project downloads

- [CAD and individual STEP/STL files](cad/) · [All print files (ZIP)](cad/print/Domino-CAD-v9-Print-Files.zip)
- [PCB V1.2B design and fabrication files](hardware/pcb/domino-quadruped-pcb-v1.2b/)
- [Firmware 0.8.32 deployment package](firmware/0.8.32/)
- [Build guide PDFs and BOM](#build-guides)

## Get started

1. Download **Domino Quadruped Studio 0.5.10** from the [releases page](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/releases/latest). Simulation works offline with no robot attached.
2. To drive hardware, follow the [LIVE hardware bring-up procedure](docs/live-hardware-bring-up.md) and the [calibration guide](docs/calibration-guide.md) before enabling any motion.
3. To build one, work through the [five build guides](#build-guides).

| System | File on the releases page | Good to know |
| --- | --- | --- |
| Windows, 64-bit | `Domino-Quadruped-Studio-0.5.10-Windows-x64.exe`, or the portable `.zip` | Not signed, so Windows shows a warning the first time |
| Mac with Apple silicon | `Domino-Quadruped-Studio-0.5.10-macOS-arm64.dmg` | Not notarized. See the [first start on a Mac](docs/quadruped-studio.md#macos-apple-silicon) |
| Linux, 64-bit | `Domino-Quadruped-Studio-0.5.10-Linux-x86_64.AppImage`, or the `.tar.gz` | New in this version. See [Linux](docs/quadruped-studio.md#linux-x86_64) |

### Build from source

You need Node.js 20 or newer for Studio and [PlatformIO](https://platformio.org/) for the firmware.

```powershell
# Firmware: build the ESP32 image
pio run -e esp32dev

# Studio: install, test, and run the desktop app from source
cd simulation/standalone
npm install
npm test
npm run desktop:start

# Firmware software-in-the-loop check and calibration storage test
./simulation/sil/test.ps1
./simulation/sil/test-calibration-storage.ps1
```

## Build guides

<table>
  <tr>
    <td width="33%" align="center"><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf"><img src="docs/guides/covers/Domino-DQ-01-Parts-List-PCB-V1.2B.jpg" alt="DQ-01 Parts List PDF front page" width="100%"></a><br><b>DQ-01 Parts List</b><br><sub>Everything to buy and print<br>PDF · 2.6 MB</sub><br><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf">View PDF</a> · <a href="https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf">Download PDF</a></td>
    <td width="33%" align="center"><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-02-Mechanical-Assembly-CAD-v9.pdf"><img src="docs/guides/covers/Domino-DQ-02-Mechanical-Assembly-CAD-v9.jpg" alt="DQ-02 Mechanical Assembly PDF front page" width="100%"></a><br><b>DQ-02 Mechanical Assembly</b><br><sub>Build the legs, body and head<br>PDF · 7.1 MB</sub><br><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-02-Mechanical-Assembly-CAD-v9.pdf">View PDF</a> · <a href="https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-02-Mechanical-Assembly-CAD-v9.pdf">Download PDF</a></td>
    <td width="33%" align="center"><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf"><img src="docs/guides/covers/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.jpg" alt="DQ-03 Electronics and Wiring PDF front page" width="100%"></a><br><b>DQ-03 Electronics and Wiring</b><br><sub>PCB V1.2B and connections<br>PDF · 6.7 MB</sub><br><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf">View PDF</a> · <a href="https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf">Download PDF</a></td>
  </tr>
  <tr>
    <td width="33%" align="center"><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.pdf"><img src="docs/guides/covers/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.jpg" alt="DQ-04 Software and Operation PDF front page" width="100%"></a><br><b>DQ-04 Software and Operation</b><br><sub>Studio, firmware, radio and driving<br>PDF · 1.4 MB</sub><br><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.pdf">View PDF</a> · <a href="https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.pdf">Download PDF</a></td>
    <td width="33%" align="center"><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf"><img src="docs/guides/covers/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.jpg" alt="DQ-05 Calibration and First Power-Up PDF front page" width="100%"></a><br><b>DQ-05 Calibration and First Power-Up</b><br><sub>First-use checks and calibration<br>PDF · 0.6 MB</sub><br><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf">View PDF</a> · <a href="https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf">Download PDF</a></td>
    <td width="33%" align="center"><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-Wiring-Drawing-A2-PCB-V1.2B.pdf"><img src="docs/guides/covers/Domino-Wiring-Drawing-A2-PCB-V1.2B.jpg" alt="A2 Wiring Drawing PDF front page" width="100%"></a><br><b>A2 Wiring Drawing</b><br><sub>Complete wiring on one sheet<br>PDF · 1.0 MB</sub><br><a href="https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-Wiring-Drawing-A2-PCB-V1.2B.pdf">View PDF</a> · <a href="https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-Wiring-Drawing-A2-PCB-V1.2B.pdf">Download PDF</a></td>
  </tr>
</table>

**Downloadable lists (CSV)**

| List | What it covers | View | Download |
| --- | --- | --- | --- |
| **Shopping list** | Every part, what to search for, and a rough price | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/Domino-Shopping-List-PCB-V1.2B.csv) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/Domino-Shopping-List-PCB-V1.2B.csv) |
| **Wire list** | All 87 leads | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/Domino-Wire-List-PCB-V1.2B.csv) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/Domino-Wire-List-PCB-V1.2B.csv) |
| **Screw list** | Every screw, with its step, length and nut | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/Domino-Fastener-List-CAD-v9.csv) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/Domino-Fastener-List-CAD-v9.csv) |

[Download all five guides, wiring drawing and lists (ZIP)](docs/guides/Domino-Manual-Pack-PCB-V1.2B.zip). The parts for one robot cost about USD 625 before tax and shipping: see the [cost overview](docs/cost-overview.md).

> **Status:** PCB V1.2B, CAD v9 and firmware 0.8.32 are design-checked, not yet bench-tested. Do the first-use checks in DQ-05 from a current-limited bench supply before you connect a battery.

## Documentation

| | |
| --- | --- |
| [Engineering overview](docs/engineering-overview.md) | Architecture, data flow, code tour and current boundaries |
| [Project overview](docs/project-overview.md) | Full tour: tracks, mechanics, electronics, firmware, repository layout and credits |
| [Bill of materials](docs/bill-of-materials.md) | The parts on the robot: electronics, servos, power, mechanics and the servo channel map |
| [Fastener guide](docs/fasteners.md) | Screw sizes, quantities and exploded views of where they go |
| [Build guide](docs/build-guide.md) | Build sequence, wiring architecture and commissioning gates |
| [As-built record](docs/build-record-template.md) | Identity, servo routing and wiring for this robot, and what is still to record |
| [Calibration guide](docs/calibration-guide.md) | Servo centring, the LIVE wizard and how the profile is stored |
| [Quadruped Studio](docs/quadruped-studio.md) | Desktop app guide |
| [Isaac Lab policy](simulation/isaac_lab/README.md) | Train the learned walking policy in Isaac Sim, the ESP32 budget, and SB-down simulation mode |
| [Virtual Lab](docs/virtual-lab.md) | Simulation, the seven LIVE views, connection safety and manual control |
| [LIVE bring-up](docs/live-hardware-bring-up.md) | Safe procedure before physical calibration or motion |
| [Control notes](docs/control-notes.md) | Coordinate frames, IK constants, servo mapping and mode flow |
| [CRSF receiver example](examples/crsf-esp32-reader/README.md) | Bench-check a receiver and inspect decoded channels |
| [Electronics](docs/electronics.md) | Power, PCB evolution and control notes |
| [Troubleshooting](docs/troubleshooting.md) | Common faults and fixes |

## License

New original code: [PolyForm Noncommercial 1.0.0](LICENSE). New original CAD and manuals: [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/). [Earlier material](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/672660543a5529a59bbcc739b03f5002c253722b/LICENSE) keeps its MIT terms where applicable. Third-party terms are unchanged.

Required Notice: Copyright (c) 2026 Charlie Frater (https://github.com/Blacksheep909/Domino-ESP32-Quadruped)

## Related work

Domino is the successor to my earlier [SpotMicro ESP32 Nitro fork](https://github.com/Blacksheep909/SpotMicroESP32-Nitro-Fork). See the [project overview](docs/project-overview.md#credits) for credits.
