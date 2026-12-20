# CAD Exports

This folder contains neutral STEP exports for the Domino prototype. They are included for inspection, measurement, adaptation, and CAD-to-simulation work.

> Work in progress: these are reference exports, not a complete manufacturing package. Validate clearances, servo fit, print tolerances, fastener sizes, and safe joint travel before building from them.

## Download the current CAD

The table is the download index for the build. Start with the full assembly, then use the separate left and right leg files to work on each module. To download one, open the file on GitHub and use the **Download raw file** button.

| File | Contents |
| --- | --- |
| [`step/latest/Domino_v8_full_robot.step`](step/latest/Domino_v8_full_robot.step) | **Complete robot**: body frame, face (OLED eyes, ToF sensor, antennas), speaker mount and all four legs in their mounted positions (151 solids). |
| [`step/latest/Domino_v8_leg_right_FR_BR.step`](step/latest/Domino_v8_leg_right_FR_BR.step) | One right-hand leg module (front-right and back-right use the same parts). |
| [`step/latest/Domino_v8_leg_left_FL_BL.step`](step/latest/Domino_v8_leg_left_FL_BL.step) | One left-hand leg module (mirror of the right leg; front-left and back-left). |
| [`step/latest/Domino_v6_body_frame.step`](step/latest/Domino_v6_body_frame.step) | **Current standalone frame:** the rails, end plates, twist plates and battery holders are unchanged. The older filename is intentional; use the full assembly above for the face and fitted legs. |

Leg features: the servo hub has hexagonal windows and no cable manager on top, the pivot and push rod have lightening windows, the servo 3 arm is slimmer in the middle, and the clamps have rounded edges. Pivot positions, holes, pins and fits are the same as v9, so the kinematics and firmware do not change. The foot and generative knee bracket are the same parts. The redesigned parts were checked for clashes and in simulation, but not load tested.

**Face geometry:** the full assembly listed above includes the face plate, front end plate, OLED bezel, ToF cradle, antennas and speaker mount. The [Studio face meshes](../simulation/urdf/generated/Domino_URDF_Parts_Combined_Final_description/meshes/v7) use the original v7 face part names; that label does not mean you need the older v6 robot STEP. Those meshes are simulation assets, not a validated slicer project. Check actual screen and sensor board fit before printing.

[Superseded CAD archive](step/archive/body-v6-leg-v9/) (v6 body and v9 legs; not for the current build): [full robot](step/archive/body-v6-leg-v9/Domino_v6_full_robot.step), [right leg](step/archive/body-v6-leg-v9/Domino_v6_leg_right_FR_BR.step), [left leg](step/archive/body-v6-leg-v9/Domino_v6_leg_left_FL_BL.step).

Units are millimetres. The pivot's bearing pocket is 6.15 mm for a 6.00 mm MR63ZZ, which gives a slide-in fit on a well-tuned FDM printer.

## Analysis

| Folder | Contents |
| --- | --- |
| [`fea_generative_bracket/`](fea_generative_bracket/) | Linear static stress (von Mises) study of the generative knee bracket under the Quadruped Studio pin-reaction load cases, with scripts, inputs and rendered results. |

## Older STEP Files

These earlier exports come from the CAD-to-URDF trail and match the older URDF assets.

| Path | Purpose |
| --- | --- |
| `step/assembly/Domino_URDF_Parts.step` | Full assembly-style STEP export for viewing the complete robot. |
| `step/combined/Domino_URDF_Parts_Combined.step` | Combined model export from the CAD-to-URDF trail. |
| `step/combined/Domino_URDF_Parts_Combined_Final.step` | Combined reference export used by the URDF and simulation work. |
| `step/parts/Body.step` | Central body and electronics cage reference. |
| `step/parts/FL.step` | Front-left leg module. |
| `step/parts/FR.step` | Front-right leg module. |
| `step/parts/BL.step` | Back-left leg module. |
| `step/parts/BR.step` | Back-right leg module. |

More design context is in [../docs/cad-design.md](../docs/cad-design.md).
