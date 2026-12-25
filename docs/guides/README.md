# Domino build guides

For the Domino PCB V1.2B, CAD v9, firmware 0.8.32 and Studio 0.5.10. PCB V1.2B is design-checked, not yet bench-tested: DQ-05 has the first-use checks.

| Guide | What it covers | View | Download |
| --- | --- | --- | --- |
| **DQ-01 Parts List** | What to buy and print | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf) |
| **DQ-02 Mechanical Assembly** | Legs, frame and head | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-02-Mechanical-Assembly-CAD-v9.pdf) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-02-Mechanical-Assembly-CAD-v9.pdf) |
| **DQ-03 Electronics and Wiring** | The PCB and every wire | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf) |
| **DQ-04 Software and Operation** | Studio, firmware, radio and driving | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.pdf) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.pdf) |
| **DQ-05 Calibration and First Power-Up** | First-use checks, calibration and fault finding | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf) |
| **Wiring drawing, A2** | The whole wiring on one page | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/pdf/Domino-Wiring-Drawing-A2-PCB-V1.2B.pdf) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/pdf/Domino-Wiring-Drawing-A2-PCB-V1.2B.pdf) |
| **Shopping list** | Every part, what to search for, and a rough price | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/Domino-Shopping-List-PCB-V1.2B.csv) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/Domino-Shopping-List-PCB-V1.2B.csv) |
| **Wire list** | All 87 leads | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/Domino-Wire-List-PCB-V1.2B.csv) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/Domino-Wire-List-PCB-V1.2B.csv) |
| **Screw list** | Every screw, with its step, length and nut | [View](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/blob/main/docs/guides/Domino-Fastener-List-CAD-v9.csv) | [Download](https://raw.githubusercontent.com/Blacksheep909/Domino-ESP32-Quadruped/main/docs/guides/Domino-Fastener-List-CAD-v9.csv) |

The [cost overview](../cost-overview.md) shows what one leg and the whole robot cost, roughly.

## Change the guides

The text is in `src`, the drawings in `figures`. `evidence/schedule.py` is the only list of wires and `evidence/fasteners.py` the only list of screws.

Rebuild:

```
python evidence/schedule.py
python evidence/fasteners.py
python figures/draw_figures.py
python figures/draw_bind.py
python build.py
python evidence/verify.py
python evidence/parts.py
```

The parts-list pictures are in `figures/bom`. To make the renders again, with Blender 5.2:

```
cd figures/bom3d
blender -b --factory-startup -P render.py -- renders
python finish.py renders ../bom
```

`photos.py` cuts the photos out of their background.
