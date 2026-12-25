---
docno: DQ-01
title: Parts List
version: PCB V1.2B, CAD v9
file: Domino-DQ-01-Parts-List-PCB-V1.2B
date: 2026-12-25
applies: Everything you need to build one Domino quadruped.
cover: fig_robot_iso
---

## The guides

Domino is a four-legged walking robot with twelve servos, a carbon tube frame and 3D printed parts. Work through the guides in order.

| Guide | What it covers |
| --- | --- |
| DQ-01 Parts List | What to buy and print |
| DQ-02 Mechanical Assembly | Building the legs, frame and head |
| DQ-03 Electronics and Wiring | Building the PCB and connecting everything |
| DQ-04 Software and Operation | Installing the software and driving the robot |
| DQ-05 Calibration and First Power-Up | Testing, calibration and fault finding |

All quantities are for one complete robot. Buy a few spare screws, nuts and washers.

### The pictures

Each picture is marked Photo or Render. A render is a computer picture: printed parts are made from the print files, and bought parts are modelled to their listed size where one is given. The pictures are not to one scale. The colour, make or layout of the part you buy can differ, so go by the text when you order.

The photos below come from other people, who let anyone use them under the licence named here. We cut each one out of its background, balanced its colour and made it smaller. Each one keeps its licence. All other pictures are our own.

- [Step-down module](https://commons.wikimedia.org/wiki/File:LM2596_buck_converter_module,_MP1584_buck_converter_module,_and_SDB628_boost_converter_module.jpg): Matthew Berardi, [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)
- [Balance charger](https://commons.wikimedia.org/wiki/File:Turnigy_Accucel_6_(7758024940).jpg): Teardown Central, [CC BY-SA 2.0](https://creativecommons.org/licenses/by-sa/2.0/)
- [MG90S servo](https://commons.wikimedia.org/wiki/File:Micro_Servo_Motor_TowerPro_MG90S_e_Acess%C3%B3rios.png): Luiz Augusto Souza de Mesquita, [CC0](https://creativecommons.org/publicdomain/zero/1.0/)
- [Motion sensor](https://www.flickr.com/photos/169136682@N02/49231939018): tvluke_, [CC0](https://creativecommons.org/publicdomain/zero/1.0/)

## Servos

| Qty | Part | Used for | Picture |
| ---: | --- | --- | --- |
| 4 | DSServo DS3240, 270 degree, 40 kg | Hips | ![DSServo DS3240](../figures/bom/ds3240.jpg)<small>Render</small> |
| 8 | DSServo DS3230, 270 degree, 30 kg | Upper and lower leg drives | ![DSServo DS3230](../figures/bom/ds3230.jpg)<small>Render</small> |
| 12 | Metal 25T servo horn with a threaded M3 hole 24 mm from the centre | One per leg servo | ![Metal 25T servo horn with a threaded M3 hole 24 mm from the centre](../figures/bom/servo_horn.jpg)<small>Render</small> |
| 2 | MG90S micro servo, with its plastic horns and screws | Move the antennas | ![MG90S micro servo](../figures/bom/mg90s.jpg)<small>Photo</small> |

Order the 270 degree version of the leg servos. The 180 degree version does not work with the firmware.

## Electronics

| Qty | Part | Notes | Picture |
| ---: | --- | --- | --- |
| 1 | Domino PCB V1.2B, 1.6 mm thick, **2 oz copper** | Order it from the Gerber files in `hardware/pcb/domino-quadruped-pcb-v1.2b` on GitHub | ![Domino PCB V1.2B](../figures/bom/pcb.jpg)<small>Render</small> |
| 1 | ESP32-DevKitC V4 (WROOM-32E) | Main controller. Its own 3.3 V regulator must be rated for 800 mA or more, because it also feeds the motion sensor, the screens and the depth sensor. Some copies of this board have a smaller one | ![ESP32-DevKitC V4 (WROOM-32E)](../figures/bom/esp32.jpg)<small>Render</small> |
| 1 | PCA9685 16-channel servo driver | | ![PCA9685 16-channel servo driver](../figures/bom/pca9685.jpg)<small>Render</small> |
| 1 | SZBK07 20 A buck converter | Makes 6.5 V for the servos | ![SZBK07 20 A buck converter](../figures/bom/szbk07.jpg)<small>Render</small> |
| 1 set | 4 M3 nylon standoffs about 8 mm long, 4 M3 nylon nuts and 4 M3 x 18 button-head screws | Hold the buck converter above the PCB | ![4 M3 nylon standoffs about 8 mm long](../figures/bom/nylon_set.jpg)<small>Render</small> |
| 1 | LM2596 step-down module, 5 V | Makes all the 5 V: ESP32, receiver, relay, power sensors, amplifier and antennas. It runs from the 6.5 V of the servo converter. DQ-03 has a load test that yours must pass | ![LM2596 step-down module](../figures/bom/lm2596.jpg)<small>Photo</small> |
| 1 | 0-25 V voltage sensor module (30 kilohm and 7.5 kilohm) | Reads the battery voltage | ![0-25 V voltage sensor module (30 kilohm and 7.5 kilohm)](../figures/bom/vsensor.jpg)<small>Render</small> |
| 1 | 10 kilohm resistor, 1 % | R3, battery signal | ![10 kilohm resistor](../figures/bom/r10k.jpg)<small>Render</small> |
| 1 | Panel push-button switch, 19 mm thread, latching, with terminals C and NO | Power switch. You choose the model. The contacts must be rated for 15 A or more at 16.8 V DC; a rating for AC only does not count. Look on AliExpress or Amazon, and check the rating in the listing. A light is optional: it must have its own resistor, run from 3.3 V and draw 12 mA at most | ![Panel push-button switch](../figures/bom/main_switch.jpg)<small>Render</small> |
| 1 | ACS712 current sensor module, 30 A type | Sits between the power switch and the buck converter. Not the 5 A or 20 A type | ![ACS712 current sensor module](../figures/bom/acs712.jpg)<small>Render</small> |
| 1 each | 6.8 kilohm and 5.1 kilohm resistor, 1 % | R1 and R2, signal of the current sensor | ![6.8 kilohm and 5.1 kilohm resistor](../figures/bom/signal_parts.jpg)<small>Render</small> |
| 4 | 1 kilohm resistor, 1 % | R4, R6, R8, R9 | ![1 kilohm resistor](../figures/bom/r1k.jpg)<small>Render</small> |
| 2 | 2 kilohm resistor, 1 % | R5, R7 | ![2 kilohm resistor](../figures/bom/r2k.jpg)<small>Render</small> |
| 2 | 100 nF ceramic capacitor, 5 mm lead pitch | C1, C2 | ![Small parts](../figures/bom/signal_parts.jpg)<small>Render</small> |
| 1 | 1500 uF electrolytic capacitor, 16 V, 105 degree C, low ESR, 12.5 mm wide, 5 mm lead pitch | C3. Stands on the board | ![1500 uF electrolytic capacitor](../figures/bom/capacitor.jpg)<small>Render</small> |
| 1 | KY-019 relay module, 5 V | Switches the servo power | ![KY-019 relay module](../figures/bom/relay.jpg)<small>Render</small> |
| 1 | GY-521 (MPU6050) motion sensor, no pins soldered on | Sits in the head. The mount fits a board of 21 x 16 mm, 1.6 mm thick | ![GY-521 (MPU6050) motion sensor](../figures/bom/gy521.jpg)<small>Photo</small> |
| 1 | XT60PW connector | Power input of the PCB | ![XT60PW connector](../figures/bom/xt60pw.jpg)<small>Render</small> |
| 1 | SpeedyBee Nano ExpressLRS 2.4 GHz receiver | | ![SpeedyBee Nano ExpressLRS 2.4 GHz receiver](../figures/bom/receiver.jpg)<small>Render</small> |
| 1 | 2.4 GHz ExpressLRS transmitter with a USB data port | For example the RadioMaster Boxer, ExpressLRS version. See Choosing a transmitter | ![2.4 GHz ExpressLRS transmitter with a USB data port](../figures/bom/transmitter.jpg)<small>Photo</small> |
| 1 | USB data cable | Must carry data, not only power | ![USB data cable](../figures/bom/usb_cable.jpg)<small>Render</small> |
| 1 set | Pin headers and sockets (2.54 mm), 14, 18, 22 and 26 AWG wire | Sockets: two 19-way and two 6-way. Headers: one 40-way strip to cut up, and two 6-way for the servo driver if it comes without | ![Pin headers and sockets (2.54 mm)](../figures/bom/pins_wire.jpg)<small>Render</small> |
| 1 set | Plug housings, 2.54 mm, with contacts: five 4-way, one 5-way, one 6-way | Head, sound and antenna leads | ![Pins, plugs and wire](../figures/bom/pins_wire.jpg)<small>Render</small> |
| 8 | Servo extension lead, 150 mm, 22 AWG | Six for the right legs, two for the antennas. The leads of the servos are too short there | ![Servo extension lead](../figures/bom/servo_extension.jpg)<small>Render</small> |
| 1.3 m | Braided cable sleeve, 8 mm, PET | Protects the servo leads, head wires and switch wires. Must open to 12 mm, so that a servo plug fits through | ![Braided cable sleeve](../figures/bom/braided_sleeve.jpg)<small>Render</small> |
| 1 set | Heat-shrink tube, 2 to 12 mm | Covers solder joints. The 12 mm size holds the ends of the braided sleeve | ![Heat-shrink tube](../figures/bom/heat_shrink.jpg)<small>Render</small> |

### Choosing a transmitter

You do not need a particular model. The transmitter must have:

- 2.4 GHz ExpressLRS, built in or as a module, to match the receiver.
- Two sticks, two 2-position switches, two 3-position switches and one button that springs back.
- At least nine channels that you can assign to those controls.
- USB joystick (HID) mode, if you want to use it as a controller in Domino Quadruped Studio. A USB port that only charges does not work for this.

The transmitter drives the robot over the ExpressLRS radio link, not over USB. The guides use the RadioMaster Boxer as the example.

### Power

| Qty | Part | Notes | Picture |
| ---: | --- | --- | --- |
| 1 | 4S LiPo battery, 1500 mAh, XT60 plug (CNHL Black Series), up to 76 x 37 x 37 mm | The robot uses one, in the rear or in the front | ![4S LiPo battery](../figures/bom/battery.jpg)<small>Render</small> |
| 1 | In-line holder for a blade fuse, with a 15 A fuse | F1, in the plus wire of the battery. The main fuse of the robot. The PCB has none | ![Fuse holder](../figures/bom/fuse_holder.jpg)<small>Render</small> |
| 1 pair | XT60 plug and socket | For the lead with fuse F1. If the battery sits in the front, you need another pair and 14 AWG wire for an extension | ![XT60 plug and socket](../figures/bom/xt60_pair.jpg)<small>Render</small> |
| 1 | LiPo balance charger | | ![LiPo balance charger](../figures/bom/charger.jpg)<small>Photo</small> |

## Head, sound and depth sensor

### Eyes

| Qty | Part | Notes | Picture |
| ---: | --- | --- | --- |
| 2 | 2.42 in SSD1309 OLED screen, 128 x 64, white, 4-pin I2C | Eyes. The board must be 72 x 43.5 mm or smaller. Many are 70 x 48 mm and do not fit | ![2.42 in SSD1309 OLED screen](../figures/bom/oled.jpg)<small>Render</small> |

The robot walks without the screens. Measure the boards before you print the face parts (DQ-02).

### Sound, depth sensor and antennas

The robot walks without these parts. You can add them later.

| Qty | Part | Notes | Picture |
| ---: | --- | --- | --- |
| 1 | MAX98357A I2S amplifier module | Must take 5 V at VIN and 3.3 V signals | ![MAX98357A I2S amplifier module](../figures/bom/max98357a.jpg)<small>Render</small> |
| 1 | 2831 speaker, 4 ohm, 3 W, 1.25 mm plug | | ![2831 speaker](../figures/bom/speaker.jpg)<small>Render</small> |
| 1 | VL53L5CX depth sensor module with pins VIN, GND, SCL, SDA, INT and LPn | Board 13 x 26 mm, two holes 20 mm apart. Must take 3.3 V at VIN and use 3.3 V signals | ![VL53L5CX depth sensor module with VIN](../figures/bom/vl53l5cx.jpg)<small>Render</small> |
| 1 | In-line holder for a blade fuse, with a 3 A fuse | F2, in the wire from the 5 V regulator to 5VA IN | ![In-line holder for a blade fuse](../figures/bom/fuse_holder.jpg)<small>Render</small> |
| 2 | 47 kilohm resistor | Only if your depth sensor module has no pull-ups at INT and LPn | ![47 kilohm resistor](../figures/bom/r47k.jpg)<small>Render</small> |

## Printed parts

DQ-02 has the print settings. The motion sensor mount fits between the face plate and the front end plate. Half of the leg parts, rod-end clamps and antennas are right-hand parts and half are left-hand parts. The feet are all the same. Knee clamps, knee brackets and rod-end clamps look the same for left and right, so the list shows one of them. Where left and right differ, the picture shows both.

The two kinds of end plate look alike. The hip holes are 3.4 mm on the hip servo side and 3.0 mm on the pivot side.

| Qty | Part | Material | Picture |
| ---: | --- | --- | --- |
| 4 | Servo hub | PLA | ![Servo hub](../figures/bom/servo_hub.jpg)<small>Render</small> |
| 4 | Servo clamp | PLA | ![Servo clamp](../figures/bom/servo_clamp.jpg)<small>Render</small> |
| 8 | Knee clamp | PETG | ![Knee clamp](../figures/bom/knee_clamp.jpg)<small>Render</small> |
| 4 | Rod clamp | PETG | ![Rod clamp](../figures/bom/rod_clamp.jpg)<small>Render</small> |
| 4 | Pivot | PETG | ![Pivot](../figures/bom/pivot.jpg)<small>Render</small> |
| 4 | Drive arm | PETG | ![Drive arm](../figures/bom/drive_arm.jpg)<small>Render</small> |
| 4 | Push rod | PETG | ![Push rod](../figures/bom/push_rod.jpg)<small>Render</small> |
| 4 | Knee bracket | PETG | ![Knee bracket](../figures/bom/knee_bracket.jpg)<small>Render</small> |
| 4 | Foot | TPE | ![Foot](../figures/bom/foot.jpg)<small>Render</small> |
| 2 | End plate, hip servo side | PLA+ | ![End plate](../figures/bom/end_plate_servo_side.jpg)<small>Render</small> |
| 1 | End plate, pivot side | PLA+ | ![End plate](../figures/bom/end_plate_pivot_side.jpg)<small>Render</small> |
| 1 | Front end plate | PLA+ | ![Front end plate](../figures/bom/front_end_plate.jpg)<small>Render</small> |
| 16 | Rod-end clamp | PLA+ | ![Rod-end clamp](../figures/bom/rod_end_clamp.jpg)<small>Render</small> |
| 1 | Battery holder | PLA+ | ![Battery holder](../figures/bom/battery_holder.jpg)<small>Render</small> |
| 1 | Top plate | PLA+ | ![Top plate](../figures/bom/top_plate.jpg)<small>Render</small> |
| 1 | Lower plate | PLA+ | ![Lower plate](../figures/bom/lower_plate.jpg)<small>Render</small> |
| 1 | Face plate | PLA+ or PETG | ![Face plate](../figures/bom/face_plate.jpg)<small>Render</small> |
| 1 | Bezel | PLA+ or PETG | ![Bezel](../figures/bom/bezel.jpg)<small>Render</small> |
| 1 | Sensor cradle, for the depth sensor | PLA+ or PETG | ![Sensor cradle](../figures/bom/sensor_cradle.jpg)<small>Render</small> |
| 1 | Speaker saddle | PLA+ or PETG | ![Speaker saddle](../figures/bom/speaker_saddle.jpg)<small>Render</small> |
| 1 | Switch bracket | PLA+ or PETG | ![Switch bracket](../figures/bom/switch_bracket.jpg)<small>Render</small> |
| 1 set | Motion sensor mount: carrier, keeper, left jaw, right jaw | PLA+ or PETG | ![Motion sensor mount: carrier](../figures/bom/motion_mount.jpg)<small>Render</small> |
| 2 | Antenna | TPU | ![Antenna](../figures/bom/antenna.jpg)<small>Render</small> |

## Carbon tube

| Qty | Buy | Size | Picture |
| ---: | --- | --- | --- |
| 9 | Carbon tube | 8 mm outside, 6 mm inside, 500 mm long | ![Carbon tube](../figures/bom/tube_photo.jpg)<small>Render</small> |

Cut them to these pieces:

| Qty | Piece | Length | Picture |
| ---: | --- | ---: | --- |
| 4 | Body rail | 500 mm | ![Body rail](../figures/bom/tube_500.jpg)<small>Render</small> |
| 4 | Upper leg (upper) | 150 mm | ![Upper leg (upper)](../figures/bom/tube_150a.jpg)<small>Render</small> |
| 4 | Upper leg (lower), the linkage tube | 150 mm | ![Upper leg (lower)](../figures/bom/tube_150b.jpg)<small>Render</small> |
| 4 | Lower leg | 200 mm | ![Lower leg](../figures/bom/tube_200.jpg)<small>Render</small> |

## Screws, small parts and tools

| Qty | Part | Used for | Picture |
| ---: | --- | --- | --- |
| 4 | M3 x 8 countersunk screw | Servo clamp to the horn | ![M3 x 8 countersunk screw](../figures/bom/m3x8_csk.jpg)<small>Render</small> |
| 4 | M3 x 14 socket-head screw | Far end of each hip | ![M3 x 14 socket-head screw](../figures/bom/m3x14.jpg)<small>Render</small> |
| 4 | M3 x 10 socket-head screw | Motion sensor mount | ![M3 x 10 socket-head screw](../figures/bom/m3x10.jpg)<small>Render</small> |
| 50 | M3 x 18 socket-head screw | Clamps, knee brackets, servo horns, PCB | ![M3 x 18 socket-head screw](../figures/bom/m3x18.jpg)<small>Render</small> |
| 14 | M3 x 20 socket-head screw | Push rods, servo clamps and switch bracket | ![M3 x 20 socket-head screw](../figures/bom/m3x20.jpg)<small>Render</small> |
| 6 | M3 x 20 countersunk screw | Face plate | ![M3 x 20 countersunk screw](../figures/bom/m3x20_csk.jpg)<small>Render</small> |
| 44 | M3 x 30 socket-head screw | Drive servos, pivots, top plate and lower plate | ![M3 x 30 socket-head screw](../figures/bom/m3x30.jpg)<small>Render</small> |
| 8 | M3 x 40 socket-head screw | Knees | ![M3 x 40 socket-head screw](../figures/bom/m3x40.jpg)<small>Render</small> |
| 6 | M2.5 x 6 button-head screw | Bezel to face plate | ![M2.5 x 6 button-head screw](../figures/bom/m25x6.jpg)<small>Render</small> |
| 2 | M2 x 5 pan-head screw | Depth sensor to its cradle | ![M2 x 5 pan-head screw](../figures/bom/m2x5.jpg)<small>Render</small> |
| 92 | M3 nyloc nut | | ![M3 nyloc nut](../figures/bom/nyloc.jpg)<small>Render</small> |
| 4 | M3 nylon nut | PCB to the top plate | ![M3 nylon nut](../figures/bom/nylon_nut.jpg)<small>Render</small> |
| 210 | Flat washer, 3.5 x 8 x 0.5 mm | Under screw heads and nuts | ![Flat washer](../figures/bom/washer.jpg)<small>Render</small> |
| 32 | Aluminium spacer, M3 x 3 mm long, 5.7 mm outside at most | Leg joints and PCB | ![Aluminium spacer](../figures/bom/spacer.jpg)<small>Render</small> |
| 4 | M3 tube bushing, 5.6 mm outside, 5 mm long at most | Far end of each hip | ![M3 tube bushing](../figures/bom/bushing.jpg)<small>Render</small> |
| 4 | MR63ZZ ball bearing, 3 x 6 x 2.5 mm | Pivots | ![MR63ZZ ball bearing](../figures/bom/bearing.jpg)<small>Render</small> |
| 1 | Loctite 242 | | ![Loctite 242](../figures/bom/threadlocker.jpg)<small>Render</small> |
| 1 | Hook-and-loop strap | Battery | ![Hook-and-loop strap](../figures/bom/strap.jpg)<small>Render</small> |
| 1 bag | Cable ties, 2.5 mm wide at most | Cables and amplifier | ![Cable ties](../figures/bom/cable_ties.jpg)<small>Render</small> |

Use grade 12.9 steel for the M3 x 18, M3 x 20 and M3 x 40 socket-head screws. The hip servos use the 16 mounting screws from their own bags, 4 each. The antenna servos use the ear, horn and centre screws from theirs. DQ-02 ends with a table of all the screws.

### Tools and supplies

- 3D printer that can print PLA, PETG and flexible filament
- Soldering iron and solder, multimeter, servo tester that shows the pulse width in microseconds, and a bench power supply with a current limit and a lead to an XT60 plug
- Load for the test of the 5 V regulator: power resistors of 5, 3.3 and 2.2 ohm, 25 W each, or an electronic load
- Hex keys 2.5 mm (long, ball end), 2 mm and 1.5 mm, 5.5 mm nut driver, small Phillips screwdriver, small flat screwdriver
- Side cutters, wire strippers, heat gun, and a crimp tool for 2.54 mm contacts unless you buy ready-made leads
- Infrared thermometer, or a multimeter with a temperature probe
- Calipers, fine-tooth saw or cut-off disc, sandpaper, dust mask, gloves, safety glasses
- Masking tape, foam tape about 1 mm thick, labels and a marker
- Stand that holds the robot with its feet off the table

## What it costs

The parts for one robot cost about USD 625 before tax and shipping. All prices are in US dollars (USD).

This is a rough estimate from December 2026, rounded and added up part by part. It is not a quote or the price of a filled shopping cart. Your total can easily be a few hundred dollars different.

| Parts for one robot | USD |
| --- | ---: |
| Four legs | 245 |
| Body, electronics and battery | 190 |
| Head: eyes, sound, depth sensor and antennas (optional) | 70 |
| Left over from full packs | 120 |
| All parts, before tax and shipping | 625 |

The legs, body and head are counted by what the robot uses: a screw from a pack of 20 costs a twentieth of the pack. You have to buy full packs and full rolls of plastic, so the rest is on a line of its own. Without the head parts, the parts come to about USD 555. The motion sensor is counted with the body.

Tax and shipping depend on where you live. This example is for delivery to New Zealand, with New Zealand GST. It does not include US taxes. The shipping is a guess.

| Reference: delivery to New Zealand | USD |
| --- | ---: |
| All parts, before tax and shipping | 625 |
| New Zealand GST, 15 % on parts from overseas | 75 |
| Shipping | 35 |
| Robot, delivered to New Zealand | 735 |

| One leg | USD |
| --- | ---: |
| Three servos | 44 |
| Three servo horns | 2 |
| Carbon tube, 500 mm | 6 |
| Screws, nuts, washers, spacers and bearing | 7 |
| Plastic for the printed parts | 2 |
| One leg, parts used | 61 |

| If you have none | USD |
| --- | ---: |
| Radio transmitter | 165 |
| LiPo balance charger | 135 |
| Soldering iron, multimeter, servo tester, bench power supply, heat gun, crimp tool, thermometer, hand tools and load resistors | 285 |
| Transmitter, charger and tools | 585 |

You also need a 3D printer, which is not counted. About 60 % of the cost of the parts is based on shop prices. The rest is estimated. The estimate uses a power switch without a light. One with a light may cost more. The PCB is counted at the price of 1 oz copper; 2 oz costs more. This exact set of parts has not been built and tested as a whole.

The parts of the body and the head are priced in `docs/cost-overview.md` on GitHub. What to search for is in `docs/guides/Domino-Shopping-List-PCB-V1.2B.csv`.
