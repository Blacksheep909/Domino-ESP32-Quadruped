## Domino Quadruped Studio 0.5.9 (firmware 0.8.31)

The newest robot geometry: redesigned v10 leg parts in the 3D robot, the Isaac Lab sim and the CAD downloads. Firmware is still **0.8.31**, so there is nothing to flash if you came from 0.5.8.

### New leg parts (leg_v10)
- **Servo hub:** hexagonal windows, and no cable manager on top. The old one could touch the upper carbon rods when a hip swung far inwards.
- **Pivot, push rod and servo 3 arm:** lightening windows and a slimmer arm. The clamps have rounded edges.
- Joints, holes, pins and fits are the same as v9, so the firmware and walking policy do not change. The foot and knee bracket are the same parts.

### Simulator
- Studio's 3D robot now has the v10 legs, and the plain X top plate is back on the body.
- The Isaac Lab robot uses the same parts. It stands and walks the same as with the v9 legs, using the walking policy in this release.

### CAD downloads
- New STEP files for the full robot (v8) and for the left and right legs are in [`cad/step/archive/body-v8-leg-v10`](https://github.com/Blacksheep909/Domino-ESP32-Quadruped/tree/main/cad/step/archive/body-v8-leg-v10).

The v10 parts have been checked for clashes and in simulation, but not load tested on a real robot yet.

Windows and Apple-silicon Mac builds are attached.
