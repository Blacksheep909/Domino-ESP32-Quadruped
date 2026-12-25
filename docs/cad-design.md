# CAD And Mechanical Design

Domino is built around a carbon-and-printed composite structure, modular 3-DoF legs, and a serviceable central electronics cage. The CAD files are included because the mechanical design is a major part of the project: firmware geometry, servo calibration, electronics packaging, and simulation work all depend on the physical layout.

> CAD v9 is design-checked; check print fit and safe joint travel on the physical assembly.

## CAD downloads

Use the [current CAD v9 download index](../cad/README.md) for the full assembly, left and right leg STEP files, printable STL files, and regeneration sources. The [generative knee bracket study](../cad/fea_generative_bracket/) contains the stress-analysis inputs and results. Mechanical assembly is illustrated in [DQ-02 (PDF)](guides/pdf/Domino-DQ-02-Mechanical-Assembly-CAD-v9.pdf).

## Design Intent

The design leaves the structure, electronics, wiring, and linkages visible and serviceable. That makes the robot easier to debug and makes the engineering decisions readable in photos, CAD views, and code review.

The body acts as an electronics spine. Printed plates and braces locate the electronics bay and leg modules, while carbon members carry longer span loads without making the body bulky.

![Domino electronics cage](images/domino-electronics-cage.jpg)

Each leg module provides:

- Hip abduction/adduction.
- Upper-leg pitch.
- Lower linkage / knee motion.

The lower mechanism is closer to a closed-chain/four-bar linkage than a simple serial arm. That affects the whole project: the CAD must provide clearance, the firmware must use the effective leg geometry, and simulation must either approximate or explicitly constrain the closed loop.

![Domino side linkage view](images/domino-linkage-side.jpg)

## Composite Cage Structure

The central chassis can be treated as a composite cage:

- Printed parts define mounting surfaces, pivots, and electronics placement.
- Carbon rods/tubes provide stiffness across longer spans.
- The PCB, receiver, regulator, and servo harnessing remain accessible.
- Leg motion remains the dominant packaging constraint rather than body width.
- Body, leg, electronics, and carbon-member changes can be iterated separately.

This modularity is reflected in the full assembly and mirrored leg exports.

## Firmware Relationship

CAD changes can affect firmware behavior. Changes to link length, servo horn clocking, pivot location, or body width may require updates to:

- IK reachability in [`src/ik.cpp`](../src/ik.cpp).
- Servo direction and trim values in [`src/leg_controller.cpp`](../src/leg_controller.cpp).
- Per-servo safety limits.
- Stand, stow, ride-height, and tilt poses in [`src/main.cpp`](../src/main.cpp).

After a mechanical change, repeat the bring-up and calibration process. Do not assume the existing trim values or safety limits still protect the mechanism.

## Simulation And URDF Notes

The URDF and Isaac Sim experiments use specific STEP snapshots. Use the simulator’s own source notes when reproducing those experiments. USD/USDZ exports are included under [`simulation/usd`](../simulation/usd).

The visual CAD import is useful, but it is not automatically a physically correct simulation. URDF-style robots are usually tree-structured, while Domino's lower leg linkage behaves more like a closed chain.

A useful simulation path is:

1. Validate one simplified leg first.
2. Match joint axes and limits to the CAD.
3. Add rods and linkage members as visual geometry where needed.
4. Add closed-chain constraints only if the simulator workflow supports them cleanly.
5. Scale to the full quadruped after one leg is controllable.

For the current training model, use the [Isaac Lab setup](../simulation/isaac_lab/README.md). Earlier CAD and simulation work is in the [engineering archive](archive/engineering/README.md).
