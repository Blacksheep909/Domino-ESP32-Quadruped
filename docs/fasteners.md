# Domino fastener guide

[Bill of materials](bill-of-materials.md) · [Build guide](build-guide.md) · [CAD downloads](../cad/README.md)

Use the shopping list to sort the hardware, then the assembly tables to find which hole it goes in. Sizes and counts are from the Domino prototype assembly instructions. Check the fit on one unpowered leg before building all four. Front and rear are from the robot's point of view; **outside** faces away from the chassis. Left and right legs are mirror images.

The counts are for the [v9 CAD](../cad/README.md). The motion sensor mount in the head needs four more M3 × 10 socket-head screws.

## Shopping list

Quantities are for one robot. The converter mounting kit is listed separately from the chassis hardware.

| Qty | Part | Where it goes |
| ---: | --- | --- |
| 4 | M3 × 8 low-head screw, head no taller than 1.7 mm | Lower-drive servo clamp to its horn |
| 4 | M3 × 14 socket-head screw | Passive hip pivots |
| 50 | M3 × 18 socket-head screw, grade 12.9 | 40 on legs and hip horns, 6 on end rail clamps, 4 on PCB |
| 14 | M3 × 20 socket-head screw, grade 12.9 | 8 push-rod pins, 4 servo-clamp pinch screws, 2 on the switch bracket |
| 6 | M3 × 20 countersunk screw | Front end plate to face plate |
| 44 | M3 × 30 socket-head screw | 32 drive-servo mounts, 8 top and lower plates, 4 leg pivots |
| 8 | M3 × 40 socket-head screw, grade 12.9 | Two knee pins per leg |
| 6 | M2.5 × 6 button-head screw | OLED bezel |
| 2 | M2 × 5 pan-head screw | Optional depth-sensor board |
| 16 | Hip-servo mounting screws supplied with the servos, 13 mm long at most | Four per hip servo; ordinary M3 screws are too thin to grip the hub |
| 8 | Screws supplied with the two MG90S servos | One ear, two horn-to-antenna and one centre screw per servo |
| 92 | M3 nyloc nut | 76 on the legs and 16 on the chassis |
| 4 | M3 nylon nut | PCB to top plate; do not substitute metal |
| 210 | 3.5 × 8 × 0.5 mm flat washer | Nominal quantity; see the exceptions below |
| 32 | M3 aluminium spacer, 3 mm long and no more than 5.7 mm OD | Seven per leg and four under the top plate |
| 4 | M3 tube bushing, 5.6 mm OD and no more than 5 mm long | Passive hip pivots |
| 4 | MR63ZZ shielded ball bearing, 3 × 6 × 2.5 mm | Lower-drive pivots |
| 1 kit | 4 M3 × 18 button-head screws, 4 M3 nylon standoffs (about 8 mm), 4 M3 nylon nuts | Buck-converter mount; verify PCB clearance and isolation |

## One leg

![Fastener positions on the outside of a right leg](images/fasteners/leg-map.png)

| Location | Qty per leg | Fastener | Insert from / retain with |
| --- | ---: | --- | --- |
| Hip servo ears to hub | 4 | Supplied hip-servo screw, up to 13 mm | Through ears, washer under each head, into the plastic hub; no nut |
| Drive servo ears to hub | 8 | M3 × 30 | Outside to inside; M3 nylocs. Omit the nut-side washer where it fouls the servo case |
| Carbon linkage rod clamps | 2 | M3 × 18 | Rod-clamp screw from inside; rod-side knee-clamp screw from outside. Both use M3 nylocs |
| Pivot to rod-clamp fork | 1 | M3 × 30 | Inside; washer under the head, washer and M3 nyloc outside. Tighten until the play is gone and the pivot still turns |
| Lower-drive servo clamp to horn | 1 | M3 × 8 low head | From inside the tube socket into the second horn hole. Fit it before inserting the tube and check the head clears it |
| Servo-clamp pinch | 1 | M3 × 20 | Outside; M3 nyloc |
| Upper-tube knee-clamp pinch | 1 | M3 × 18 | Outside; M3 nyloc |
| Pivot to lower drive shaft | 1 | M3 × 18 | Outside, through MR63ZZ bearing and servo clamp into shaft; no washer or nut |
| Upper drive arm to shaft and horn | 2 | M3 × 18 | Outside, washer under each head. Lower screw into shaft, upper into second horn hole; check the upper screw clears the servo |
| Push rod to upper drive arm and to lower pivot | 2 | M3 × 20 | Outside; washer under head and M3 nyloc on the inside, without a nut-side washer |
| Knee bracket pinch screws around lower tube | 2 | M3 × 18 | Outside; M3 nylocs. The foot is a press fit, no screw |
| Knee bracket to upper-tube clamp and to rod-side clamp | 2 | M3 × 40 | Outside; washer under head, washer and M3 nyloc inside |
| Pivot, drive arm and knee-clamp pin holes | 7 | M3 × 3 mm spacers | Two in the pivot, one in the upper drive arm and one in each end of both knee clamps; keep them flush |

Use one washer under each head and nut for the standard through-bolted clamps unless the table says otherwise. A nyloc must engage its nylon ring. A pivot should move freely without play; don't tighten it like a clamp. Keep threadlocker off plastic and out of bearings. Check that each fastener seats before tightening; a screw that bottoms out is not holding the parts together.

[Exploded push-rod pins](images/fasteners/push-rod.png) · [Exploded knee and spacer stack](images/fasteners/knee.png)

## Frame and leg installation

![Exploded hip mount showing both servo-horn screws and the passive pivot screw entering from opposite sides](images/fasteners/hip.png)

| Location | Qty per robot | Fastener | Insert from / retain with |
| --- | ---: | --- | --- |
| Hip horn to frame plate | 8 | M3 × 18 | Through the plate towards the hip with a washer under each head. Lower hole goes into the shaft, upper into the horn; check it clears the servo. Rear hips face the rear plate; front hips face the middle-front plate |
| Passive end of each hip | 4 | M3 × 14 with tube bushing | Through the lower plate hole from the side away from the leg. Screw threads into the plate, tip runs in the bushing in the hub. No nut or threadlocker; front pair are reached through the eye openings |
| Front and rear rail-end clamps | 6 | M3 × 18 | Heads above the top rails and below the bottom rails; washers and M3 nylocs. The two rear top clamps are in the next row |
| Switch bracket on the two rear top clamps | 2 | M3 × 20 | From above through the bracket and the clamp; M3 nyloc and washer below. Without the bracket, use M3 × 18 as on the other clamps |
| Top plate into top middle clamps | 4 | M3 × 30 | Down through the corners; washer and M3 nyloc under each clamp |
| Lower plate into bottom middle clamps | 4 | M3 × 30 | Up through the corners; washer and M3 nyloc above each clamp |
| PCB to top plate | 4 | M3 × 18 | Down through a washer and the top plate; 3 mm spacer before the PCB, nylon nut below. PCB components face down. The v9 top plate has slots for the board's hole spacing |

[Rail clamp positions](images/fasteners/rails.png) · [Exploded top plate](images/fasteners/top-plate.png) · [Exploded PCB stack](images/fasteners/pcb.png)

## Face and antennas

![Exploded bezel with six screw locations, two screens and the centre sensor cradle](images/fasteners/bezel.png)

| Location | Qty per robot | Fastener | Insert from / retain with |
| --- | ---: | --- | --- |
| Front end plate to face plate | 6 | M3 × 20 countersunk | From the countersunk side of the frame plate into the face plate; heads flush, no nuts. Fit before the front legs |
| MG90S to face plate | 2 | Supplied MG90S ear screw | From the rear into each servo's lower ear mount; shafts point outwards |
| Antenna to horn, then horn to shaft | 6 | Supplied MG90S horn screws | Two small screws fasten each horn into its antenna pocket; the centre screw goes through the antenna into the shaft |
| OLED bezel to face plate | 6 | M2.5 × 6 button head | From the front, three top and three bottom, into the plastic. No nuts or washers |
| OLED boards and sensor cradle rim | 0 | Captured by the bezel | Retain the PCB edges and cradle rim between bezel and face plate. The bezel should sit flush without pressing the glass or wires |
| Optional depth sensor to cradle | 2 | M2 × 5 pan head | Through the board from the lens side into the plastic, no nuts or washers. Verify the board's 20 mm hole spacing before fitting |

Finish the front hip pivot screws before installing the screens. Leave the battery disconnected until the [power and protection checks](build-guide.md) are complete.

[Exploded face-to-frame mount](images/fasteners/face-mount.png) · [Exploded depth-sensor mount](images/fasteners/depth-sensor.png)
