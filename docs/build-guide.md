# Build guide

The current illustrated instructions are the [Domino build guides](guides/README.md) for CAD v9, PCB V1.2B, firmware 0.8.32 and Studio 0.5.10.

| Step | Guide |
| --- | --- |
| 1. Buy and print the parts | [DQ-01 Parts List (PDF)](guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf) · [Shopping list (CSV)](guides/Domino-Shopping-List-PCB-V1.2B.csv) · [CAD downloads](../cad/README.md) |
| 2. Assemble the robot | [DQ-02 Mechanical Assembly (PDF)](guides/pdf/Domino-DQ-02-Mechanical-Assembly-CAD-v9.pdf) · [Fastener list (CSV)](guides/Domino-Fastener-List-CAD-v9.csv) |
| 3. Wire the electronics | [DQ-03 Electronics and Wiring (PDF)](guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf) · [A2 Wiring Drawing (PDF)](guides/pdf/Domino-Wiring-Drawing-A2-PCB-V1.2B.pdf) |
| 4. Install software and bind the radio | [DQ-04 Software and Operation (PDF)](guides/pdf/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.pdf) |
| 5. First power-up and calibration | [DQ-05 Calibration and First Power-Up (PDF)](guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf) |

[Download all manuals (ZIP)](guides/Domino-Manual-Pack-PCB-V1.2B.zip).

Use the first-power-up checks before enabling motion. Keep a physical power-isolation method and the chassis supported. Record the actual hardware variants, wiring and calibration in the [build record](build-record-template.md).

For development, see [Studio source and builds](quadruped-studio.md), [engineering overview](engineering-overview.md) and [simulation setup](../simulation/isaac_lab/README.md). The [software-in-the-loop harness](../simulation/sil/) compiles the production controller against simulated Arduino hardware for development without energizing physical servos.
