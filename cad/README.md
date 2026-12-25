# CAD Exports

STEP files of the Domino robot, and one STL file for each printed part.

> v9 is the current CAD. It is design-checked, not yet printed and built as a complete set. Print one pivot and one servo hub first and check them against your servos, tubes and bearings.

![Domino v9 CAD from the front](../docs/images/cad-v9-front.jpg)

## Download the current CAD (v9)

To download a file, open it on GitHub and use the **Download raw file** button. Units are millimetres.

| File | Contents |
| --- | --- |
| [`step/latest/Domino_v9_full_robot.step`](step/latest/Domino_v9_full_robot.step) | **Complete robot:** frame, head, switch bracket, speaker mount and all four legs in place (37 MB). |
| [`step/latest/Domino_v9_leg_right.step`](step/latest/Domino_v9_leg_right.step) | One right leg. Front right and back right use the same parts. |
| [`step/latest/Domino_v9_leg_left.step`](step/latest/Domino_v9_leg_left.step) | One left leg, the mirror of the right one. |
| [`print/`](print/) | One STL per printed part. [Download them all (ZIP)](print/Domino-CAD-v9-Print-Files.zip). |
| [`source/`](source/) | The scripts that make and check these files. |

"v9" is the version of the whole robot. It uses the v10 legs from the v8 robot.

## What changed from v8

- All frame plates have open 8.5 mm holes for the four 8 mm rails. Before, the hole for one bottom rail was closed on three plates.
- The two plates that carry the hip servo horns have 3.4 mm screw holes, so an M3 screw passes through.
- The four PCB holes in the top plate are short slots that reach the hole pattern of the board (137.4 × 83.6 mm).
- The spring clamps are gone.
- New parts: switch bracket and a motion sensor mount in the head.
- Both battery places are 4.5 mm further forward on the rails. The holder itself did not change.
- The face bezel, top plate, switch bracket and servo hubs carry a small FRTR.lab mark. It changes no hole, joint or mounting face.

Leg geometry, pivots and tube lengths are the same as in v8, so the kinematics and calibration do not change. Quadruped Studio and the simulation still show the v8 body.

## Printed parts

| File in `print/` | Pieces | Notes |
| --- | ---: | --- |
| `end_plate_servo_side` | 2 | Rear and middle-front frame plates |
| `end_plate_pivot_side` | 1 | Middle-rear frame plate |
| `front_end_plate` | 1 | Front frame plate, carries the face |
| `top_plate` | 1 |  |
| `lower_plate` | 1 |  |
| `battery_holder` | 1 | Rear or front, see [Battery places](#battery-places) |
| `rod_end_clamp_right, _left` | 16 | 8 of each |
| `speaker_saddle` | 1 |  |
| `switch_bracket_16mm or _19mm` | 1 | For a panel switch with a 16 or 19 mm thread. You choose the switch: see DQ-01 |
| `face_plate` | 1 |  |
| `face_bezel` | 1 |  |
| `sensor_cradle` | 1 |  |
| `antenna_right, _left` | 2 | 1 of each |
| `motion_mount_carrier, _keeper, _jaw_right, _jaw_left` | 4 | 1 of each. Holds the MPU6050 in the head, where firmware 0.8.32 expects it |
| `servo_hub_right, _left` | 4 | 2 of each |
| `servo_clamp_right, _left` | 4 | 2 of each |
| `pivot_right, _left` | 4 | 2 of each |
| `rod_clamp_right, _left` | 4 | 2 of each |
| `knee_clamp_right, _left` | 8 | 4 of each |
| `drive_arm_right, _left` | 4 | 2 of each |
| `push_rod_right, _left` | 4 | 2 of each |
| `knee_bracket_right, _left` | 4 | 2 of each |
| `foot` | 4 |  |

`_right` and `_left` are for the two sides of the robot. Screws are in the [fastener guide](../docs/fasteners.md).

## Battery places

The robot runs on **one** battery. Put it in the rear or in the front. Never connect two.

| | Rear (standard) | Front |
| --- | ---: | ---: |
| Holder to the end plate in front of it | 1.0 mm | 1.0 mm |
| Holder to hip servo, hip 30° out | 1.72 mm | 1.72 mm |
| Holder to hip servo, hip 35° out | 1.00 mm | 1.00 mm |
| Middle of the pack behind the front edge of the holder | 45 mm | 59.5 mm |
| Pack to the nearest part | 4.0 mm, switch | 2.5 mm, head wires |
| Lead | Reaches the XT60 | Needs an XT60 extension. The way through the body is 190 to 200 mm; with bends and slack plan 250 to 300 mm and measure your robot first |

- Use a 1 mm strip between the holder and the end plate in front of it to set the place.
- The pack in the model is 76 × 37 × 37 mm. Listed 4S 1500 mAh packs are 73.5 to 76 mm long. Measure yours.
- In front, strap the pack towards the rear of the holder. Further forward it presses on the head wires.
- The front lead goes through the end plate window and under the heatsinks of the 6.5 V converter, with about 1 mm to spare. Tie it down so that it cannot touch them.
- **These gaps were measured in the CAD, not on a robot.** They cover every thigh and knee position. The head wires, heatsinks and switch are drawn from assumed sizes.

## Know before you build

- **Swing every leg by hand**, in and out to its limits, before you power a servo.
- **Assumed sizes.** The motion sensor board, the depth sensor board and the wire routes in the model are drawn from assumed sizes. Measure your own boards before printing their mounts.
- **Motion sensor.** Firmware 0.8.32 expects it in the head mount, chip to the robot's left. Firmware 0.8.31 and earlier expects it on the PCB of V1.1B.

## Older versions

| Folder | Contents |
| --- | --- |
| [`step/archive/battery-holder-relief/`](step/archive/battery-holder-relief/) | A holder with cut rail clips. Never printed. Not needed since the holder moved forward. |
| [`step/archive/body-v8-leg-v10/`](step/archive/body-v8-leg-v10/) | v8 robot with v10 legs: [full robot](step/archive/body-v8-leg-v10/Domino_v8_full_robot.step), [right leg](step/archive/body-v8-leg-v10/Domino_v8_leg_right_FR_BR.step), [left leg](step/archive/body-v8-leg-v10/Domino_v8_leg_left_FL_BL.step) and the [v6 body frame](step/archive/body-v8-leg-v10/Domino_v6_body_frame.step). `source/build_robot.py` starts from these files. |
| [`step/archive/body-v6-leg-v9/`](step/archive/body-v6-leg-v9/) | v6 body with v9 legs: [full robot](step/archive/body-v6-leg-v9/Domino_v6_full_robot.step), [right leg](step/archive/body-v6-leg-v9/Domino_v6_leg_right_FR_BR.step), [left leg](step/archive/body-v6-leg-v9/Domino_v6_leg_left_FL_BL.step). |

The [Studio face meshes](../simulation/urdf/generated/Domino_URDF_Parts_Combined_Final_description/meshes/v7) are simulation files, not print files.

## Analysis

| Folder | Contents |
| --- | --- |
| [`fea_generative_bracket/`](fea_generative_bracket/) | Linear static stress (von Mises) study of the generative knee bracket under the Quadruped Studio pin-reaction load cases, with scripts, inputs and rendered results. |

## Older STEP Files For Simulation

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
