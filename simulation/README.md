# Simulation Exports

For current simulation entry points, see [Quadruped Studio](standalone/) and the [native Isaac Lab model](isaac_lab/). The USD exports documented below are historical CAD-to-Isaac-Sim reference files.

## Files

| Path | Purpose |
| --- | --- |
| `isaac/` | Isaac Sim / Isaac Lab bring-up notes, URDF topology report, and validation tooling. |
| `standalone/` | Domino Virtual Lab: interactive 3D firmware and CAD testing environment. |
| `urdf/generated/` | Generated URDF package from the CAD export. This is reference material, not a final training articulation. |
| `usd/Domino_Isaac_SIM.usd` | Lightweight Isaac Sim-oriented USD scene/export. |
| `usd/Domino_Quadruped.usd` | Domino quadruped USD export. |
| `usd/Domino_USD_Parts_Combined_Final.usdz` | Packaged combined USDZ export from the CAD-to-simulation trail. |

The historical URDF/USD exports support visual inspection and import tooling. For current policy training, use the [Isaac Lab setup](isaac_lab/README.md). Early model notes are in the [engineering archive](../docs/archive/engineering/README.md).
