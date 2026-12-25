---
docno: DQ-02
title: Mechanical Assembly
version: CAD v9
file: Domino-DQ-02-Mechanical-Assembly-CAD-v9
date: 2026-12-25
applies: Print the parts, build the four legs, and put the robot together.
cover: fig_robot_side
---

## Before you start

Get everything on the parts list in DQ-01 first. Keep to this order. Many screws cannot be reached once the next part is on.

1. Print the parts and cut the carbon tubes.
2. Set the servos.
3. Build the four legs on the bench.
4. Join the face plate to the front end plate and fit the antenna servos and the antennas.
5. Slide the frame together, then fit the legs and the power switch.
6. Fit the speaker, the PCB and the top plate.
7. Turn the robot over and do the wiring (DQ-03).
8. Fit the motion sensor, the depth sensor and the screens.
9. Fit the lower plate.

The PCB is built before step 6. You can do that while the parts print.

### Left, right, inside and outside

- Front, rear, left and right are the robot's own, as if you sat on it. The face is at the front.
- The outer side of a leg faces away from the body. The inner side faces the body.
- Left legs are mirror images of right legs. The steps are the same for both.
- The drawings show the back-right leg, seen from outside and behind, unless the caption says otherwise.

![The frame and legs from above, with all 16 rod-end clamps. All four knees point to the rear. The top plate, lower plate, battery holder and switch bracket are left out so you can see the servos and clamps.](../figures/fig_leg_plan.png)

You need two right legs and two left legs. The two right legs are built the same way, but their servos are set for one corner of the robot. Label each leg and fit it only there.

### Tools

- Hex keys: 2.5 mm (long, ball end), 2 mm and 1.5 mm
- 5.5 mm nut driver or spanner
- Small Phillips screwdriver
- Fine-tooth saw or cut-off disc, sandpaper and masking tape
- Calipers or a ruler
- Servo tester that shows the pulse width in microseconds and goes from 1000 to 1850
- Marker and small labels

### Tightening screws

- Clamps: tight enough that the tube cannot turn or slide. Any more can split the clamp.
- Joints that move: tight enough to take out the play, with the joint still turning freely.
- Nyloc nuts: the plastic ring faces away from the part. The end of the screw must come out of the ring.
- Screws into plastic: turn them in slowly by hand. Stop as soon as the head touches.
- Screws into metal: use a drop of Loctite 242. Keep it off the plastic, which it can crack.
- Servo horns: if your horns have a small clamp screw at the hub, tighten it as soon as the horn is in position.

## Print the parts

The part files are in the `cad/print` folder of the project on GitHub: `github.com/Blacksheep909/Domino-ESP32-Quadruped`. Each file is one part, already lying on the side that goes on the print bed.

### Leg parts

| Part | Right | Left | Material | File |
| --- | :---: | :---: | --- | --- |
| Servo hub | 2 | 2 | PLA | servo_hub |
| Servo clamp | 2 | 2 | PLA | servo_clamp |
| Knee clamp | 4 | 4 | PETG | knee_clamp |
| Rod clamp | 2 | 2 | PETG | rod_clamp |
| Pivot | 2 | 2 | PETG | pivot |
| Drive arm | 2 | 2 | PETG | drive_arm |
| Push rod | 2 | 2 | PETG | push_rod |
| Knee bracket | 2 | 2 | PETG | knee_bracket |

| Part | Total | Material | File |
| --- | :---: | --- | --- |
| Foot | 4 | TPE | foot |

Right parts end in `_right`, left parts in `_left`.

![The printed parts of one leg, not to scale.](../figures/fig_parts_sheet.png)

### Body and head parts

| Part | Right | Left | Material | File |
| --- | :---: | :---: | --- | --- |
| Rod-end clamp | 8 | 8 | PLA+ | rod_end_clamp |
| Antenna | 1 | 1 | TPU | antenna |
| Motion sensor mount, jaw | 1 | 1 | PLA+ or PETG | motion_mount_jaw |

| Part | Total | Material | File |
| --- | :---: | --- | --- |
| End plate, hip servo side | 2 | PLA+ | end_plate_servo_side |
| End plate, pivot side | 1 | PLA+ | end_plate_pivot_side |
| Front end plate, with wings for the face | 1 | PLA+ | front_end_plate |
| Battery holder | 1 | PLA+ | battery_holder |
| Top plate | 1 | PLA+ | top_plate |
| Lower plate | 1 | PLA+ | lower_plate |
| Face plate | 1 | PLA+ or PETG | face_plate |
| Bezel | 1 | PLA+ or PETG | face_bezel |
| Sensor cradle | 1 | PLA+ or PETG | sensor_cradle |
| Motion sensor mount, carrier | 1 | PLA+ or PETG | motion_mount_carrier |
| Motion sensor mount, keeper | 1 | PLA+ or PETG | motion_mount_keeper |
| Speaker saddle | 1 | PLA+ or PETG | speaker_saddle |
| Switch bracket | 1 | PLA+ or PETG | switch_bracket_19mm |

The switch bracket takes a switch with a 19 mm thread. For a 16 mm switch, print `switch_bracket_16mm` instead.

### Print settings

- 0.4 mm nozzle, 0.2 mm layers.
- PETG leg parts: about 20 % infill, 2 to 3 walls. Give the knee bracket at least 4 walls, because the load sits at its screw holes.
- PLA and PLA+ parts: about 20 % infill, 2 to 3 walls.
- TPE feet: 20 % infill, 3 walls.
- Turn tree supports on for the leg parts. Print the antennas without supports.

### Check the fit first

Print one pivot and one servo hub before the rest.

1. Press an MR63ZZ bearing into the round pocket of the pivot. It should go in with light pressure and stay there.
2. Push a 3 mm spacer into one of the pivot's other two holes. It must not stick out on either side.
3. Put a drive servo in a side pocket of the hub. It should drop in without force, with its ears flat on the hub.
4. If a fit is too tight or too loose, adjust your printer's flow or hole compensation and print them again.

### Measure the boards that go in the head

Screens and sensor boards with the same name come in several sizes. Measure yours before you print the head parts.

| Board | What fits |
| --- | --- |
| Screen board | 72 x 43.5 mm, 1.6 mm thick |
| Screen glass | 60.5 x 37.5 mm, no more than 2 mm above the board |
| Parts and solder behind the screen board | No more than 2.3 mm high |
| Motion sensor board | 21 mm along the row of holes, 16 mm across, 1.6 mm thick, no pins soldered on |
| Depth sensor board | 13 x 26 mm, 1.6 mm thick, two 2 mm holes 20 mm apart |

> **CAUTION** Many 2.42 in screens have a 70 x 48 mm board. That is too tall for the 44.1 mm pocket. Do not cut or force the board. Use a screen that fits, or change the face parts to suit yours.

## Cut the carbon tubes

You need nine tubes, 500 mm long, 8 mm outside and 6 mm inside. Leave four whole. Cut three into 150 mm pieces and two into 200 mm pieces.

| Piece | Length | Per leg | Where it goes |
| --- | ---: | ---: | --- |
| Upper leg (upper) | 150 mm | 1 | From the lower drive servo to the knee. It carries the leg. |
| Upper leg (lower) | 150 mm | 1 | The linkage tube, from the pivot to the knee. |
| Lower leg | 200 mm | 1 | From the knee bracket to the foot. |

Upper leg (lower) is not the lower leg: it is one of the two 150 mm tubes.

![Cutting plan for the nine tubes.](../figures/fig_tubes.png)

> **WARNING** Carbon dust is harmful. Cut wet or with dust extraction, and wear a mask and gloves.

1. Measure each piece from the fresh end, after the cut before it. Wrap masking tape round the mark and cut through the tape.
2. Sand the end square and smooth.
3. Check that the piece slides into a printed clamp.

## Set the servos

Do this before any horn goes on. It turns each shaft to the position it has when the robot stands. That position is different for every joint, so each servo belongs to one place on the robot.

1. Find the servo in the table and set the servo tester to that pulse width, in microseconds. Connect the servo. The shaft turns and stops.
2. Unplug it. Do not turn the shaft afterwards.
3. Label the servo and the end of its cable with leg and joint, for example "front right, upper".
4. Repeat for the other servos.

| Leg | Hip servo | Lower drive servo | Upper drive servo |
| --- | ---: | ---: | ---: |
| Front left | 1462 | 1771 | 1341 |
| Front right | 1281 | 1080 | 1451 |
| Back left | 1388 | 1623 | 1230 |
| Back right | 1355 | 1080 | 1510 |

Set both antenna servos to 1500.

Each leg has one 40 kg servo for the hip. The two 30 kg servos drive the leg. The lower drive servo sits low in the hub and turns the upper leg. The upper drive servo sits high and turns the drive arm. Studio calls them LOWER and UPPER.

## Build a leg

Use the three servos labelled for this leg. Quantities are for one leg. In each drawing the new parts have dark outlines and the parts already fitted are light grey.

![The joints of a leg. The steps use these names.](../figures/fig_linkage.png)

### Step: Fit the hip servo

You need: servo hub, 40 kg servo.

![Hip servo into the end of the hub.](../figures/fig_x_hub.png)

<!-- F:hip -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Hip servo ears to the end of the hub | Servo bag screw, 13 mm long at most | 4 | End of the hub | The plastic of the hub | 1 each |

<!-- /F -->

1. Hold the hub with the raised numbers 2 and 3 on top. The open end is where the hip servo goes.
2. Put the servo in the open end, shaft pointing out. The shaft must be near the top, on the side with the numbers.
3. Fit the four screws through the servo's ears into the hub. There are no nuts.

The holes in the hub are 3.8 mm wide and 10 mm deep, and the ears are 3 mm thick. A screw longer than 13 mm reaches the bottom before it holds the servo. An M3 screw is too thin to grip here.

### Step: Fit the two drive servos

You need: two 30 kg servos.

![Drive servos into the side of the hub.](../figures/fig_x_hub_drives.png)

<!-- F:drives -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Drive servo ears to the hub, 4 each | M3 x 30 | 8 | Outer side | Nyloc nut | 2 each |

<!-- /F -->

1. Put the lower drive servo in the pocket at number 2, next to the hip servo. Its shaft faces out and sits low.
2. Put the upper drive servo in the pocket at number 3. Its shaft faces out and sits high.
3. Bring the cables to the inner side of the hub before you push the servos home. The cable of the lower drive servo comes out at the bottom, the other one at the top.
4. Fit four screws through the ears of each servo from the outer side.
5. Put the washers and nuts on the inner side and tighten. On two holes of each servo the nut sits close to the servo case. If the washer does not fit there, leave it out.
6. Tie the three cables together loosely on the inner side. Nothing may cross the outer side, where the linkage moves.

> **CAUTION** The next steps cover five of these eight screws. Check now that all of them are tight.

### Step: Build the pivot and upper leg (lower)

You need: pivot, MR63ZZ bearing, two 3 mm spacers, rod clamp, knee clamp, upper leg (lower) (150 mm).

![Pivot and upper leg (lower).](../figures/fig_x_pivot_rod.png)

<!-- F:rod -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Knee clamp onto the tube | M3 x 18 | 1 | Outer side | Nyloc nut | 2 |
| Rod clamp onto the tube | M3 x 18 | 1 | Inner side | Nyloc nut | 2 |
| Pivot in the fork of the rod clamp | M3 x 30 | 1 | Inner side | Nyloc nut | 2 |

<!-- /F -->

1. Press the bearing into the round pocket of the pivot, from the outer side.
2. Press a spacer into each of the pivot's other two holes.
3. Slide the rod clamp onto one end of the tube and the knee clamp onto the other, 20 mm deep. Look through the pin hole of each clamp: the tube must stop just short of it.
4. Turn the clamps until their pin holes are parallel. Tighten one screw in each clamp.
5. Put the pivot in the fork of the rod clamp. Fit the M3 x 30 from the inner side, with its nut on the outer side.
6. Tighten it until the play is gone and the pivot still turns freely.

Each knee clamp has two extra 3 mm holes. Leave them empty.

### Step: Fit upper leg (upper)

You need: servo horn, servo clamp, upper leg (upper) (150 mm), knee clamp.

The servo clamp goes on first, because the tube covers its screw.

![Servo clamp onto the lower drive servo.](../figures/fig_x_servo_clamp.png)

![Upper leg (upper) and its clamps.](../figures/fig_x_thigh.png)

<!-- F:upper -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Servo clamp to the horn, inside the tube socket | M3 x 8 countersunk | 1 | Open end of the tube socket | Thread in the horn | None |
| Servo clamp onto the tube | M3 x 20 | 1 | Outer side | Nyloc nut | 2 |
| Knee clamp onto the tube | M3 x 18 | 1 | Outer side | Nyloc nut | 2 |

<!-- /F -->

1. Press a horn onto the lower drive servo, without turning the shaft. Its arm must point down and to the rear at 45 degrees. If it falls between two teeth, use the nearer one.
2. Hold the servo clamp on the horn. Line up its two small holes with the servo shaft and with the threaded hole in the horn.
3. Put Loctite on the M3 x 8 countersunk. Put it in through the open end of the tube socket and screw it into the horn. The 2 mm hex key goes in through the hole in the outer wall.
4. Slide the tube in and out of the clamp. It must clear the screw head. Only a countersunk screw sits deep enough.
5. Slide the knee clamp onto the tube. Push the other end of the tube 24 mm into the servo clamp.
6. Set the knee clamp so its pin hole is 160 mm from the centre of the servo shaft, and parallel to the shaft.
7. Tighten both clamps.

The horn hole for the servo shaft stays empty for now. Its screw goes in with the pivot.

### Step: Fit the pivot

You need: the pivot with upper leg (lower), from the third step.

![Pivot onto the lower drive servo.](../figures/fig_x_pivot_on.png)

<!-- F:pivot -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Through the bearing and the servo clamp | M3 x 18 | 1 | Outer side | Thread in the servo shaft | None |

<!-- /F -->

1. Put the pivot over the servo clamp with its bearing on the centre of the lower drive servo. Upper leg (lower), the linkage tube, hangs down and to the rear, beside upper leg (upper).
2. Put Loctite on the screw. Fit it through the bearing and the servo clamp into the servo shaft. Do not use a washer here: it would rub on the pivot.
3. Tighten only until the play is gone. There is a small gap behind the bearing, so a tight screw clamps the pivot.
4. Swing the pivot by hand. If it drags, back the screw off a little.

If the screw stops before its head reaches the bearing, shorten it by a millimetre or two.

### Step: Fit the drive arm

You need: servo horn, drive arm, one 3 mm spacer.

![Drive arm onto the upper drive servo.](../figures/fig_x_arm.png)

<!-- F:arm -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Drive arm, lower hole | M3 x 18 | 1 | Outer side | Thread in the servo shaft | 1 |
| Drive arm, middle hole | M3 x 18 | 1 | Outer side | Thread in the horn | 1 |

<!-- /F -->

1. Press a horn onto the upper drive servo, without turning the shaft. Its arm must point straight up.
2. Put the drive arm on the horn. Put Loctite on both screws and fit them.
3. The upper of the two screws comes about 1 mm out of the back of the horn. Check that it does not touch the servo.
4. Press a spacer into the hole at the top of the drive arm.

### Step: Fit the push rod

You need: push rod.

![Push rod between the drive arm and the pivot.](../figures/fig_x_drive.png)

<!-- F:push -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Push rod to the drive arm | M3 x 20 | 1 | Outer side | Nyloc nut | 1 |
| Push rod to the pivot | M3 x 20 | 1 | Outer side | Nyloc nut | 1 |

<!-- /F -->

1. Put the upper fork of the push rod over the top of the drive arm and fit the first screw.
2. Put the lower fork over the free hole of the pivot and fit the second screw.
3. Put the washers under the heads only. With a second washer the screw is too short for the nut.
4. Tighten until the play is gone, then check that both joints turn freely.

### Step: Build the lower leg

You need: lower leg tube (200 mm), knee bracket, foot.

![Lower leg, knee bracket and foot.](../figures/fig_x_shank.png)

<!-- F:shank -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Knee bracket onto the lower leg tube | M3 x 18 | 2 | Outer side | Nyloc nut | 2 each |

<!-- /F -->

1. Push the tube through the knee bracket until its top end is level with the top of the bracket.
2. Fit the two screws across the split in the bracket and tighten them.
3. Push the foot onto the bottom of the tube until it stops, about 19 mm in. It is a press fit and needs no screw or glue.

### Step: Join the knee

You need: the lower leg, four 3 mm spacers.

![Knee bracket onto the two knee clamps.](../figures/fig_x_knee.png)

<!-- F:knee -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Bracket to the knee clamp of upper leg (upper) | M3 x 40 | 1 | Outer side | Nyloc nut | 2 |
| Bracket to the knee clamp of upper leg (lower) | M3 x 40 | 1 | Outer side | Nyloc nut | 2 |

<!-- /F -->

1. Press a spacer into each end of the pin hole in both knee clamps, level with the face. One knee clamp is on upper leg (upper) and the other is on upper leg (lower).
2. Put the knee bracket over the knee clamp of upper leg (upper) and fit the first screw.
3. Swing the bracket until its other pair of holes lines up with the knee clamp of upper leg (lower). Fit the second screw.
4. Tighten until the play is gone, then check that both joints turn freely.

### Step: Check the leg

1. Count the screws against the overview drawing. A leg has 27 screws, counting the four of the hip servo.
2. Measure between the centres of the joints. Upper leg (upper) and upper leg (lower) must be the same length, 160 mm each. If they differ, loosen a clamp and slide it.
3. Move the leg slowly through its range by hand, without forcing the servos.
4. Nothing may bind or touch, and the linkage must never fold the wrong way.
5. Fix any stiff joint now. Once the robot is together, most of these screws are hard to reach.

Build the other three legs. For the left legs, use the left parts and look at the drawings as if in a mirror.

### Overview: right leg

Quantities are for one right leg. Build two.

![Every screw of a right leg, pulled out along its own line.](../figures/fig_all_leg_right.png)

<!-- Q:leg -->

| Type | Size | Qty | Where |
| --- | --- | :---: | --- |
| Socket head screw | M3 x 18 mm | 8 | Upper leg (lower), upper leg (upper), pivot, drive arm, knee bracket |
| Socket head screw | M3 x 20 mm | 3 | Upper leg (upper), push rod |
| Socket head screw | M3 x 30 mm | 9 | Drive servos, upper leg (lower) |
| Socket head screw | M3 x 40 mm | 2 | Knee |
| Countersunk screw | M3 x 8 mm | 1 | Upper leg (upper) |
| From the servo bags | Servo bag screw of the hip servos, up to 13 mm | 4 | Hip servo |
| Nyloc nut | M3 | 19 | |
| Flat washer | M3 | 42 | |
| Aluminium spacer | M3 x 3 mm | 7 | |

<!-- /Q -->

### Overview: left leg

Quantities are for one left leg. Build two.

![Every screw of a left leg, pulled out along its own line.](../figures/fig_all_leg_left.png)

<!-- Q:leg -->

| Type | Size | Qty | Where |
| --- | --- | :---: | --- |
| Socket head screw | M3 x 18 mm | 8 | Upper leg (lower), upper leg (upper), pivot, drive arm, knee bracket |
| Socket head screw | M3 x 20 mm | 3 | Upper leg (upper), push rod |
| Socket head screw | M3 x 30 mm | 9 | Drive servos, upper leg (lower) |
| Socket head screw | M3 x 40 mm | 2 | Knee |
| Countersunk screw | M3 x 8 mm | 1 | Upper leg (upper) |
| From the servo bags | Servo bag screw of the hip servos, up to 13 mm | 4 | Hip servo |
| Nyloc nut | M3 | 19 | |
| Flat washer | M3 | 42 | |
| Aluminium spacer | M3 x 3 mm | 7 | |

<!-- /Q -->

## Build the back of the head

Do this on the bench. The rails and the front legs block these screws later.

### Step: Join the two plates

You need: front end plate, face plate.

![Face plate onto the front end plate, seen from behind.](../figures/fig_x_head_mount.png)

<!-- F:face -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Front end plate to the face plate | M3 x 20 countersunk | 6 | Rear | The plastic of the face plate | None |

<!-- /F -->

1. Lay the face plate face down. Put the front end plate on it with the countersunk side of its six holes facing up.
2. Turn the screws in slowly, and back off half a turn every two turns. Stop when the heads are flush.

### Step: Fit the antenna servos

You need: two MG90S servos, set to 1500 microseconds.

![Antenna servos into the back of the face plate. The front end plate is not drawn.](../figures/fig_x_mg90s.png)

<!-- F:ear -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Lower ear of each antenna servo | Screw from the MG90S bag | 2 | Middle of the head | The plastic of the face plate | None |

<!-- /F -->

1. Lower each servo into its slot, shaft pointing outwards.
2. Fix its lower ear with one screw. The upper ear needs none.
3. Lead each cable to the rear through the window of the end plate on its own side.

### Step: Fit the antennas

You need: two antennas, and the single-arm horn and screws from each MG90S bag.

![Right antenna, seen from behind.](../figures/fig_x_antenna.png)

<!-- F:antenna -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Horn arm to the antenna, 2 each | Small screw from the MG90S bag | 4 | Outer side | The horn | None |
| Horn to the servo shaft, 1 each | Centre screw from the MG90S bag | 2 | Outer side | Thread in the servo shaft | None |

<!-- /F -->

1. Press a horn into the pocket of each antenna. Fix it with the two small screws.
2. With the MG90S still at its centre, push the horn onto the shaft so the antenna stands straight up.
3. Fit the centre screw through the hole in the antenna.
4. Move each antenna gently by hand, from 85 degrees back to 40 degrees forward. It must not touch anything.

> **WARNING** Never plug an unchanged MG90S cable into the servo driver. The driver gives 6.5 V and an MG90S takes 6 V at most. DQ-03 shows how to connect it.

Leave the screens and the bezel off for now. You reach two of the front leg screws through the eye openings.

## Build the frame and fit the legs

Four carbon rails run through four end plates. The back legs hang between the two rear plates, and the front legs between the two front plates.

### Step: Slide the parts onto the rails

You need: four 500 mm tubes, the head, 3 end plates, 1 battery holder, 16 rod-end clamps, a 1 mm thick strip of plastic.

![Order of the parts on the rails, spread out.](../figures/fig_x_rails.png)

<!-- F:clamps -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Front clamps on the top rails | M3 x 18 | 2 | Above | Nyloc nut | 2 each |
| Front and rear clamps on the bottom rails | M3 x 18 | 4 | Below | Nyloc nut | 2 each |

<!-- /F -->

The rear and middle-front plates are the hip servo side plates. The middle-rear plate is the pivot side plate; its small side holes are 3 mm instead of 3.4 mm.

1. Mark these positions on one rail with tape, measured from its rear end.

| Part | From the rear end |
| --- | --- |
| 4 rear clamps | 0 to 20.5 mm |
| Rear end plate | 20.5 to 30.5 mm |
| Battery holder | 39 to 133 mm |
| Strip of plastic, 1 mm | 133 to 134 mm |
| Middle-rear end plate | 134.5 to 144.5 mm |
| 4 middle clamps | 144.5 to 164.5 mm |
| 4 middle clamps | 334.5 to 354.5 mm |
| Middle-front end plate | 354.5 to 364.5 mm |
| Front end plate | 469.5 to 479.5 mm |
| 4 front clamps | 480.5 to 500 mm |

2. Hold the four front clamps in the gap between the front end plate and the face plate. Push each rail through the plate and its clamp, and stop 1 mm short of the face plate.
3. Slide the rest on from the rear in this order: middle-front end plate, 8 middle clamps, middle-rear end plate, battery holder, rear end plate, 4 rear clamps. The battery holder goes on the two bottom rails only and needs no screws. Put the plastic strip between it and the middle-rear plate. The holder must sit this far forward, or the hip servos of the back legs touch it.
4. Turn every clamp so its screw hole is upright. On the top rails the screw hole is on the side towards the middle of the robot. On the bottom rails it is on the side away from the middle.

![Rear clamps and their screws, seen from behind.](../figures/fig_x_rear_clamps.png)

![Front clamps and their screws, seen from the front. The face plate is not drawn.](../figures/fig_x_front_clamps.png)

5. Fit the six screws and leave them loose. On the top rails the head goes on top. On the bottom rails it goes underneath.
6. Leave the two rear top clamps and the 8 middle clamps empty. The switch bracket, the top plate and the lower plate use them later.

### Step: Fit the legs

You need: for each leg, one servo horn and one M3 tube bushing.

![A back-right leg between the two rear plates.](../figures/fig_leg_install.png)

![The screws that hold a back-right leg.](../figures/fig_x_body.png)

<!-- F:legfit -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| End plate, lower hole at the hip servo | M3 x 18 | 1 | Side away from the leg | Thread in the servo shaft | 1 |
| End plate, upper hole at the hip servo | M3 x 18 | 1 | Side away from the leg | Thread in the horn | 1 |
| End plate at the other end of the hub, lower hole | M3 x 14 | 1 | Side away from the leg | The plastic of the end plate | None |

<!-- /F -->

| Leg | Plate at the hip servo, two M3 x 18 | Plate at the other end, one M3 x 14 |
| --- | --- | --- |
| Back left, back right | Rear | Middle-rear |
| Front left, front right | Middle-front | Front |

1. Press a horn onto the hip servo, without turning the shaft. Its arm must point straight up when the leg hangs straight down.
2. Push the tube bushing into the hole at the other end of the hub. It must not stick out.
3. Slide the two end plates apart, put the leg between them and close them up. The hip servo faces the rear of the robot on all four legs.
4. Line up the horn with the two holes in the plate.
5. Put Loctite on the two M3 x 18 screws and fit them. The lower one goes into the servo shaft and the upper one into the horn. Tighten them firmly.
6. The upper screw comes about 1.5 mm out of the back of the horn. Check that it does not touch the servo.
7. At the other end, fit the M3 x 14 through the lower hole of the plate. Its tip goes into the bushing, and the leg swings on it. Stop when the head touches the plate. Use no nut and no Loctite.
8. Fit the other three legs the same way, each at the corner on its label.
9. Swing each leg in and out, to 30 degrees each way. It must not touch the rails or the battery holder. If a hip servo comes closer than 1 mm to the battery holder, move the holder forward against the strip.

The M3 x 14 must not be longer than 15 mm, or it hits the bottom of the hole in the hub.

![The screws of a front leg. Use a long hex key for the one at the front.](../figures/fig_x_front_leg.png)

On the front legs, the two M3 x 18 screws go in from the middle bay. The M3 x 14 goes in from the front, through the eye opening.

### Step: Fit the power switch

You need: switch bracket, power switch with its leads soldered on and in their braided sleeve (DQ-03, Connect the power switch).

![Switch bracket onto the two rear top clamps, seen from behind.](../figures/fig_x_switch.png)

<!-- F:switch -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Switch bracket and the rear clamps on the top rails | M3 x 20 | 2 | Above | Nyloc nut | 1 each |

<!-- /F -->

1. Push the switch into the bracket from behind the robot. The button faces the rear.
2. Slide the switch nut over the sleeve and tighten it by hand, plus a quarter turn.
3. Lead the wires through the window of the rear end plate, then along the inside of the top rail to the middle bay.
4. Bring the bracket in from behind, with the switch going through the window of the plate, and rest it on the two rear top clamps. The switch must not touch the plate.
5. Fit the two screws with a washer under each nut. Leave them loose.

### Step: Square the frame

1. Move every plate to its mark. Push the middle clamps up against the middle plates.
2. Measure the frame from corner to corner, both ways. The two diagonals must match to within 1 mm.
3. Tighten the eight screws of the front and rear clamps, including the two of the switch bracket.
4. Check again that every leg swings freely.

### Step: Bring the servo cables to the middle bay

You need: braided sleeve, 12 mm heat-shrink tube, six 150 mm servo extension leads, cable ties.

The PCB sits in the middle bay, between the two middle plates. Every cable goes there through the large windows of the end plates.

1. Cover the three cables of each leg with a braided sleeve (DQ-03, Cover the cables).
2. Back legs: lead the three cables through the window of the middle-rear plate, on the same side as the leg.
3. Front legs: lead the three cables along the inside of the front bay, then back through the window of the middle-front plate.
4. Swing the leg fully in and fully out. Leave enough slack that no cable pulls tight.
5. Tie the sleeve to the frame at both ends of the loop.
6. Right legs: plug an extension lead onto each cable in the middle bay, colour to colour. Wrap tape round the joint so that it cannot come apart.
7. Leave the ends unconnected until DQ-03.

## Fit the PCB and the top plate

The PCB hangs under the top plate with its parts facing down. Fit the speaker first, then join the PCB to the top plate, then fit both to the robot.

### Step: Fit the speaker

You need: speaker saddle, speaker and amplifier with their leads soldered on (DQ-03, Connect the sound), a cable tie no wider than 2.5 mm.

![Speaker saddle onto the bottom rails.](../figures/fig_x_saddle.png)

1. Push the speaker into the saddle from below, cone facing down.
2. Put the amplifier on the shelf and hold it with the cable tie.
3. Press the saddle onto the two bottom rails from above until both clips snap on. The centre of the speaker sits 315 mm from the rear end of the rails.

No screws are used here.

### Step: Fit the PCB to the top plate

You need: top plate, finished PCB, four 3 mm spacers.

![PCB under the top plate.](../figures/fig_x_pcb.png)

<!-- F:pcb -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Top plate, spacer and PCB | M3 x 18 | 4 | Above | Nylon nut | 1 each |

<!-- /F -->

1. Put the four screws with their washers down through the plate. The holes are short slots, so the screws can line up with the PCB.
2. Put a spacer on each screw, then the PCB, parts facing down and the XT60 connector towards the rear.
3. Fit the nylon nuts finger tight, plus a quarter turn. Do not use steel nuts here: they sit next to live copper.

### Step: Fit the top plate

You need: the top plate with the PCB.

![Top plate onto the middle clamps. The PCB is not drawn.](../figures/fig_x_top.png)

<!-- F:top -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Top plate and the top middle clamps | M3 x 30 | 4 | Above | Nyloc nut | 2 each |

<!-- /F -->

1. Check that the leg screws you reach from the middle bay are tight: the M3 x 18 screws of the front legs and the M3 x 14 screws of the back legs. The PCB covers them.
2. Lower the plate onto the top rails, with its corner holes over the holes in the four top middle clamps. No cable may lie between a plate and a rail.
3. Fit the four screws. They also close the clamps on the rails.
4. Fold both antennas back by hand, but not completely flat: they would press on the end plates.
5. Turn the robot over on something soft and do the wiring (DQ-03) while the bottom is open.

## Finish the head

The robot still lies upside down. Solder the leads of every part before you fit it, and test the parts on the table first (DQ-03).

### Step: Fit the motion sensor

You need: motion sensor with four thin wires soldered on, carrier, keeper, left jaw, right jaw.

![Motion sensor mount, seen from below and behind. The front end plate is not drawn.](../figures/fig_x_gyro.png)

<!-- F:gyro -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Keeper and carrier to the two jaws | M3 x 10 | 4 | Below | The plastic of the jaws | None |

<!-- /F -->

The sensor stands on edge in the gap between the front end plate and the face plate. It hangs from the two round posts at the bottom of the face plate.

1. Check the board. There must be no pins on it, and the wires must lie flat against its back, the side without the chip.
2. Hook the right jaw over the right-hand post and the left jaw over the left-hand post, both from the inside of the pair.
3. Slide the board into the slot of the carrier. The side with the chip faces the robot's left. The edge with the row of holes faces the rear.
4. Lead the wires up along the back of the board.
5. Push the carrier straight up between the jaws until it touches the posts.
6. Put the keeper under the board and fit the four screws through the keeper and the carrier into the jaws. Tighten them evenly.
7. Try to move the board. It must sit firm, because any play spoils the balance.

![Leads of the head, seen from behind. The battery holder is not drawn.](../figures/fig_head_wires.png)

8. Lead the four wires to the rear through the right-hand window, right next to the centre post. Tie them to the post.

### Step: Fit the depth sensor to its cradle

You need: depth sensor with six thin wires soldered on (DQ-03, Connect the depth sensor), sensor cradle.

![Depth sensor onto its cradle.](../figures/fig_x_tof.png)

<!-- F:tof -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Depth sensor to its cradle | M2 x 5 | 2 | Front | The plastic of the cradle | None |

<!-- /F -->

1. Feed the wires through the hole in the cradle.
2. Lay the sensor in the sloping recess, with the lens facing out.
3. Fit the two screws until the heads just touch the board.

### Step: Fit the eyes

You need: two screens with their leads soldered on, the cradle, bezel.

The bezel holds the screens and the cradle in place. Only the bezel has screws.

![What holds a screen, cut from top to bottom.](../figures/fig_head_section.png)

![Screens, cradle and bezel onto the face plate.](../figures/fig_x_eyes.png)

<!-- F:eyes -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Bezel to the face plate | M2.5 x 6 button head | 6 | Front | The plastic of the face plate | None |

<!-- /F -->

1. Check that the M3 x 14 screws of both front legs are tight. The screens cover them.
2. Push the cradle into the middle opening from the front. The sensor must look down at the ground when the robot stands.
3. Feed the leads of each screen through its opening, and on through the window of the end plate on the same side. The six wires of the depth sensor go through the left-hand window. The leads of each window go through one braided sleeve (DQ-03, Cover the cables).
4. Lay each screen flat in its pocket. It must drop in without force, level with the front of the face plate. If it sits proud, a wire or solder joint is holding it up.
5. Put the bezel on. It must lie flat on the face plate before any screw goes in, and it must not touch the glass.
6. Fit the six screws, three along the top and three along the bottom. Do not use longer ones: they reach the bottom of the hole before they hold.
7. Shake the head gently. If a screen or the cradle rattles, put thin foam tape on the edge of the board or rim. Keep it off the glass.

### Overview: the face

![Every screw of the face, pulled out along its own line.](../figures/fig_all_head.png)

![The two antenna servos, seen from behind. The front end plate is not drawn.](../figures/fig_all_head_rear.png)

<!-- Q:face -->

| Type | Size | Qty | Where |
| --- | --- | :---: | --- |
| Socket head screw | M3 x 10 mm | 4 | Motion sensor |
| Countersunk screw | M3 x 20 mm | 6 | Face plate |
| Button head screw | M2.5 x 6 mm | 6 | Bezel |
| Pan head screw | M2 x 5 mm | 2 | Depth sensor |
| From the servo bags | Screw of the MG90S | 2 | Antenna servos |
| From the servo bags | Small screw of the MG90S | 4 | Antennas |
| From the servo bags | Centre screw of the MG90S | 2 | Antennas |

<!-- /Q -->

## Close the body

Do the checks before first power in DQ-03 while the bottom is still open.

### Step: Fit the lower plate

You need: lower plate.

![Lower plate onto the bottom middle clamps.](../figures/fig_x_lower.png)

<!-- F:lower -->

| Where | Screw | Qty | Goes in from | Held by | Washers |
| --- | --- | ---: | --- | --- | --- |
| Lower plate and the bottom middle clamps | M3 x 30 | 4 | Below | Nyloc nut | 2 each |

<!-- /F -->

1. Tuck all the leads inside the bay. Keep them away from the hubs.
2. Hold the lower plate under the bottom rails, with its front window under the speaker.
3. Fit the four screws. They also close the clamps on the rails.
4. Measure the frame diagonals once more.

### Step: Try the battery in its holder

> **CAUTION** Only try the fit here and leave the battery's plug open. DQ-05 says when to connect it.

You need: battery, hook-and-loop strap.

![Battery into the rear holder.](../figures/fig_x_battery.png)

1. Measure the battery. The CAD has room for one of 76 x 37 x 37 mm.
2. Put it in the holder, with its rear end 12 mm in front of the rear edge of the holder. Nearer to the rear it comes too close to the power switch.
3. Close the strap round both. Check that nothing presses on the battery.
4. Hold its plug next to the XT60 of the PCB. With the fuse lead between them (DQ-03) it must reach without pulling. Then take the battery out again.

### If you want the battery in the front

The robot runs on one battery, in the rear or in the front. Never connect two. The rear is the standard place. In the front, the weight moves forward and the battery needs a longer lead.

1. Move the battery holder: take off the head and the front clamps, and slide the holder onto the bottom rails between the middle-front plate and the front end plate. The simplest time for this is when you slide the parts onto the rails.
2. Put the 1 mm strip between the holder and the front end plate, as at the rear. The holder then sits 374 to 469 mm from the rear end of the rails.
3. Strap the battery at the rear of the holder. Its rear end sits 2.5 mm behind the rear edge of the holder. Further forward it presses on the wires of the head.
4. Swing both front legs by hand, 30 degrees each way. Nothing may touch the holder, the battery or its lead.
5. Make the longer lead as in DQ-03, "If the battery sits in the front".

| Smallest gap, measured in the CAD | Rear | Front |
| --- | ---: | ---: |
| Hip servo to the holder, hip 30 degrees out | 1.7 mm | 1.7 mm |
| Hip servo to the holder, hip 35 degrees out | 1.0 mm | 1.0 mm |
| Holder to the end plate in front of it | 1.0 mm | 1.0 mm |
| Battery to the nearest part | 4.0 mm, power switch | 2.5 mm, head wires |

Your prints, servos and wires can differ, so check the gaps by hand.

### Overview: the body

The legs, the head and the wiring are not drawn. The screws of the legs are shown where they go into the end plates.

![Every screw of the body, pulled out along its own line.](../figures/fig_all_body.png)

<!-- Q:body -->

| Type | Size | Qty | Where |
| --- | --- | :---: | --- |
| Socket head screw | M3 x 14 mm | 4 | Legs to the end plates |
| Socket head screw | M3 x 18 mm | 18 | Rail clamps, legs to the end plates, PCB |
| Socket head screw | M3 x 20 mm | 2 | Switch bracket |
| Socket head screw | M3 x 30 mm | 8 | Top plate, lower plate |
| Nyloc nut | M3 | 16 | |
| Nylon nut | M3 | 4 | |
| Flat washer | M3 | 42 | |
| Aluminium spacer | M3 x 3 mm | 4 | |

<!-- /Q -->

### Final checks

1. Every clamp is tight and the frame is square.
2. Every leg moves through its range by hand without binding.
3. No cable is pinched, pulls tight or touches a moving part.
4. The motion sensor does not move in its mount.

Go to DQ-05 for the first power-up. A servo in the wrong position can break a leg, so do not skip it.

## All the screws

Quantities are for the whole robot. Buy a few spares of each size. The screws and standoffs under the 6.5 V converter are listed in DQ-03.

<!-- F:all -->

| Type | Size | Qty | Where |
| --- | --- | :---: | --- |
| Socket head screw | M3 x 10 mm | 4 | Motion sensor |
| Socket head screw | M3 x 14 mm | 4 | Legs to the end plates |
| Socket head screw | M3 x 18 mm | 50 | Upper leg (lower), upper leg (upper), pivot, drive arm, knee bracket, rail clamps, legs to the end plates, PCB |
| Socket head screw | M3 x 20 mm | 14 | Upper leg (upper), push rod, switch bracket |
| Socket head screw | M3 x 30 mm | 44 | Drive servos, upper leg (lower), top plate, lower plate |
| Socket head screw | M3 x 40 mm | 8 | Knee |
| Countersunk screw | M3 x 8 mm | 4 | Upper leg (upper) |
| Countersunk screw | M3 x 20 mm | 6 | Face plate |
| Button head screw | M2.5 x 6 mm | 6 | Bezel |
| Pan head screw | M2 x 5 mm | 2 | Depth sensor |
| From the servo bags | Servo bag screw of the hip servos, up to 13 mm | 16 | Hip servo |
| From the servo bags | Screw of the MG90S | 2 | Antenna servos |
| From the servo bags | Small screw of the MG90S | 4 | Antennas |
| From the servo bags | Centre screw of the MG90S | 2 | Antennas |
| Nyloc nut | M3 | 92 | |
| Nylon nut | M3 | 4 | |
| Flat washer | M3 | 210 | |
| Aluminium spacer | M3 x 3 mm | 32 | |

<!-- /F -->
