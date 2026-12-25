---
docno: DQ-03
title: Electronics and Wiring
version: PCB V1.2B, firmware 0.8.32
file: Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B
date: 2026-12-25
applies: Build the Domino PCB V1.2B and connect every wire of the robot.
cover: board
---

## Before you start

This guide is for the board with DOMINO QUADRUPED PCB V1.2B printed on the solder side.

> **NOTE** PCB V1.2B is design-checked, not yet bench-tested. Make the first tests with a current-limited bench supply, and stop if a value is not as described. DQ-05 says when to connect the battery.

DQ-02 asks you to solder leads onto some parts before you fit them. The chapters "Connect the power switch", "Connect the sound" and "Connect the depth sensor" show how.

### Parts

| Part | Qty |
| --- | ---: |
| Domino PCB V1.2B, 1.6 mm, 2 oz copper | 1 |
| ESP32-DevKitC (WROOM-32E) | 1 |
| PCA9685 16-channel servo driver | 1 |
| SZBK07 converter | 1 |
| M3 nylon standoff, 8 mm, with an M3 x 18 button-head screw and a nylon nut | 4 |
| LM2596 regulator module | 1 |
| Voltage sensor module, 0 to 25 V | 1 |
| ACS712 current sensor module, 30 A type | 1 |
| KY-019 relay module, 5 V | 1 |
| Power switch, 15 A or more at 16.8 V DC | 1 |
| XT60PW connector | 1 |
| In-line fuse holder with a 15 A blade fuse (F1) | 1 |
| In-line fuse holder with a 3 A blade fuse (F2) | 1 |
| XT60 plug and socket, for the lead with fuse F1 | 1 pair |
| ExpressLRS receiver | 1 |
| GY-521 motion sensor | 1 |
| 2.42 in OLED screen, 4-pin I2C | 2 |
| MAX98357A amplifier | 1 |
| Speaker, 4 ohm, 3 W | 1 |
| MG90S antenna servo | 2 |
| VL53L5CX depth sensor module | 1 |
| Resistor, 1 %, 1 kilohm | 4 |
| Resistor, 1 %, 2 kilohm | 2 |
| Resistor, 1 %, 5.1 kilohm | 1 |
| Resistor, 1 %, 6.8 kilohm | 1 |
| Resistor, 1 %, 10 kilohm | 1 |
| Ceramic capacitor, 100 nF, 5 mm lead pitch | 2 |
| Low-ESR capacitor, 1500 uF, 16 V, 12.5 mm wide, 5 mm lead pitch | 1 |
| Pin socket, 2.54 mm, 19-way, for the ESP32 | 2 |
| Pin socket, 2.54 mm, 6-way, for the servo driver | 2 |
| Pin header strip, 2.54 mm, 40-way, to cut up for the plugs | 1 |
| Plug housings, 2.54 mm, with contacts: five 4-way, one 5-way, one 6-way | 1 set |
| Wire: 14 AWG, 18 AWG, 22 AWG and 26 AWG | 1 set |
| Servo extension lead, 150 mm | 8 |
| Braided cable sleeve, 8 mm | 1.3&nbsp;m |
| Heat-shrink tube, 2 to 12 mm | 1 set |

DQ-01 has the details of each part.

### Tools

- Soldering iron with a medium chisel tip, and solder for electronics
- Multimeter
- Infrared thermometer, or a multimeter with a temperature probe
- Bench power supply with a current limit, and a lead from it to an XT60 plug
- Side cutters, wire strippers and a small flat screwdriver
- Heat gun
- Small cable ties, masking tape and a pen
- Safety glasses

### Working safely

- Disconnect the battery, the bench supply and USB before you touch a wire.
- Use the bench supply with its current limit for every first test. Use the battery only after DQ-05 tells you to.
- The PCB has no fuse. Fuse F1 in the battery lead protects the whole robot. Never run without it.
- Never leave the battery connected when you are not with the robot.
- Never connect USB while the XT60 has power.

## Paper template

Print this page at 100 %, without "fit to page". Lay your own parts on it before you order the board.

![V1.2B in true size, parts side.](../figures/template.svg)

1. Measure the 100 mm line. If it is not 100 mm, change the print setting.
2. Lay every module on its outline. Its pins must meet the holes.
3. Look at the narrow places below. If two parts touch, do not order the board.

| Narrow place | Gap |
| --- | ---: |
| Large capacitor C3 to the heatsink | 0.3 mm |
| Voltage sensor to the PWR plug and R8 | 0.3 mm |
| Voltage sensor to the heatsink | 0.6 mm |
| Current sensor to the 6.5 V converter | 1.0 mm |
| XT60 to the rear end plate, for plug and wires | 34.8 mm |

## The whole robot

![Every wire of the robot.](../figures/system.svg)

The same drawing is on one A2 page, `Domino-Wiring-Drawing-A2-PCB-V1.2B.pdf`. Each later chapter shows one part of it, with the same names and colours.

### Power

![The way the power takes, from the battery to the servos.](../figures/power_path.svg)

The power switch turns the whole robot off. The relay turns only the leg servos off.

| Supply | Made by | Feeds |
| --- | --- | --- |
| 12.8 to 16.8 V | Battery | 6.5 V converter, voltage sensor |
| 6.5 V | 6.5 V converter | Leg servos through the relay, 5 V regulator |
| 5 V | 5 V regulator, from the 6.5 V | ESP32, receiver, relay, both power sensors, and fuse F2 |
| 5 V after fuse F2 (5VA) | The same 5 V regulator | Amplifier, antennas |
| 3.3 V | ESP32 | Motion sensor, screens, depth sensor, servo driver |

There are only these two converters. Never connect another regulator to 5VA IN.

Fuse F1 goes in the plus wire of the battery, close to the battery. It protects the wiring against a short circuit. It does not protect the relay or the servos against too much current. Its size, 15 A, is calculated and not tested. Fuse F2 protects the wires to the amplifier and the antennas.

### Limits

| Part | Limit |
| --- | --- |
| Relay, and so all leg servos together | 10 A |
| 6.5 V converter | 20 A according to sellers, not measured |
| 5 V regulator | 3 A at most, and less from only 6.5 V. See "Load-test the 5 V regulator" |
| PWR plug | 0.2 A in total |
| 3.3 V, all plugs together | 0.5 A, and only with an ESP32 board whose regulator is rated for 800 mA |

## Know the board

Put the board in front of you with the ESP32 outline on the right and its USB end away from you. All drawings use this view. It is also what you see in the robot when it lies upside down with its front to the right.

![PCB V1.2B with its parts.](../figures/board.svg)

### The plugs

![The plug field in the corner by the head.](../figures/plug_field.svg)

Square pad: pin 1. White: used in this guide. Grey: stays empty.

> **CAUTION** The order of the pins on a sensor or screen is often not the order on the plug. Always join name to name.

| Plug | Use | Note |
| --- | --- | --- |
| IBUS | Not used | Shares its pin with USB. Unplug it to load firmware |
| BUZZER, SONAR A, SONAR B, FEET | Not used | FEET shares pins with the other three. Never fit both |
| AUX I2C | Not used | On the same wires as the servo driver. A fault here can stop the servos |
| SPARE IO | Not used | 3.3 V only |
| PWR | Not used | Small sensors only, 0.2 A in total |

## Solder the small parts

You need: nine resistors, two 100 nF capacitors, pin headers, pin sockets.

![Places and values of the small parts.](../figures/small_parts.svg)

1. Solder R1 to R9 and C1 and C2 flat on the board. They fit either way round.
2. Solder the sockets: two 19-way for the ESP32 and one 6-way at each end of the servo driver. Use the ESP32 and the servo driver to hold them straight, then pull these out. The servo driver needs a 6-way header, pins down, at each end. Its row of 16 holes on the PCB stays empty.
3. Cut the header strip: five 4-way for CRSF, GYRO, EYE 1, EYE 2 and ANTENNAS, one 5-way for AMP and one 6-way for DEPTH. Solder them. Leave the other plugs out.
4. Check with the meter: about 5.1 kilohm between the two pads of R2, and about 10 kilohm between the two pads of R3.

## Fit the converters

You need: 6.5 V converter with its standoffs, screws and nuts, 5 V regulator, 14 AWG wire in two colours.

![The 6.5 V converter and the 5 V regulator.](../figures/fit_power.svg)

### Step: Solder them

1. Put the 6.5 V converter on its standoffs. Its battery input points to the ESP32, its output to the XT60.
2. Compare BATTERY IN and 6.5V OUT on the board with the names on the converter. Join each pair with a short 14 AWG wire. Plus is the round pad.
3. Solder the 5 V regulator with OUT + and OUT - at the USB edge.

![The 6.5 V converter stands clear of the PCB.](../figures/converter_side.svg)

### Step: Set 6.5 V

![Setting the 6.5 V converter.](../figures/set_65.svg)

1. Set the bench supply to 15 V and 0.5 A, with its output off. Connect it as drawn.
2. Switch it on. Turn the brass screw slowly until the meter reads 6.5 V. It can take many turns.
3. If the supply goes into its current limit, switch off and look for a wrong wire.

### Step: Set 5.0 V

![Setting the 5 V regulator.](../figures/set_50.svg)

1. Turn the brass screw of the regulator until the meter reads 5.0 V.
2. Switch off and on. You must read 6.5 V and 5.0 V again.
3. Switch off and disconnect the supply.

### Step: Load-test the 5 V regulator

You need: a load you can set, such as an electronic load or power resistors: 5, 3.3 and 2.2 ohm, 25 W each.

This one regulator makes all the 5 V of the robot. It gets only 6.5 V, and its data sheet promises 5 V only from 7 V upwards. So test your own module before anything hangs on it. The ESP32 is still out.

1. Take the regulator's input from the 6.5 V converter, with the bench supply at 15 V and 1.5 A.
2. Connect the load to OUT + and OUT - of the regulator: 5 ohm for 1.0 A, 3.3 ohm for 1.5 A, 2.2 ohm for 2.2 A. Leave each on for ten minutes.
3. Turn the 6.5 V converter down to 6.2 V and test again. Then set it back to 6.5 V.

| At 1.0, 1.5 and 2.2 A | Must read |
| --- | --- |
| Between OUT + and OUT - | 4.9 V or more |
| Case of the chip, the black part on the largest metal tab | Below 85 °C |

If it fails, do not fit fuse F2. The robot then runs without sound and antennas. Do not add a second regulator.

> **CAUTION** The load resistors get very hot. Put them on something that does not burn.

## Fit the other modules

You need: XT60PW connector, current sensor, relay, voltage sensor, 1500 uF capacitor, 14 AWG wire in two colours.

![Names on the modules, the large capacitor and the servo wires.](../figures/fit_modules.svg)

1. Solder the capacitor upright. Long leg in the square pad marked +. The pale stripe is minus.
2. Solder the XT60 with its opening to the outside. Compare + and -.
3. Solder the current sensor, the relay and the voltage sensor, flat on the board. Compare every name with the drawing. If the names on your module are in another order, it does not fit this PCB.
4. Solder two 14 AWG wires to SERVO + and SERVO -. Cut them so that they reach the terminal of the servo driver. Leave them loose for now.

> **WARNING** A capacitor fitted the wrong way round can burst.

> **CAUTION** Coming from a V1.1B robot? Leave out its loose 10 kilohm, 6.8 kilohm, 5.1 kilohm and 100 nF parts. This board has them. With both, the voltage and current readings are wrong.

## Check the board

The ESP32 and the servo driver are still out.

### Step: Look for short circuits

Disconnect everything and set the meter to continuity. Fuse F2 is out. None of these pairs may beep for longer than a few seconds.

| One probe | Other probe |
| --- | --- |
| XT60 + | XT60 - |
| 6.5V OUT + | 6.5V OUT - |
| SERVO + | SERVO - |
| ESP32 socket 5V | ESP32 socket GND |
| ESP32 socket 3.3V | ESP32 socket GND |
| ESP32 socket 5V | 5VA IN + |
| 5VA IN + | 5VA IN - |

Now set the meter to ohms. Measure from XT60 - to 6.5V OUT -. It must read close to 0 ohm. The converter makes this connection, not the board. If it does not, stop. The battery reading and the current reading need it.

### Step: Measure the voltages

![Where to measure.](../figures/check_points.svg)

1. Join SWITCH C and NO with a short 14 AWG wire, for this test only.
2. Set the bench supply to 15 V and 0.5 A. Connect it to the XT60 and switch it on.

| Place | Must read | If not |
| --- | --- | --- |
| 1. 6.5V OUT | 6.5 V | Set the 6.5 V converter again |
| 2. ESP32 socket 5V | 5.0 V | Set the 5 V regulator again |
| 3. R3 | 1.9 V | At 3.0 V, R3 is not connected |
| 4. C1 | 1.1 V | At 2.5 V, R2 is not connected |
| 5. SERVO | 0 V | The relay must be off. Compare its pins with the drawing |
| 6. 5VA IN | 0 V | Fuse F2 must be out. If it is, 5VA touches another supply. Find the short circuit |

3. Switch off, disconnect the supply and take the test wire out.
4. Plug in the ESP32 and the servo driver. Screw SERVO + to V+ and SERVO - to GND of the servo driver.

## Mount the PCB and run the wires

Fit the PCB to the top plate as in DQ-02, with the XT60 to the rear. Leave the robot upside down.

![Where the cables run. The robot lies upside down, front to the right.](../figures/routing.svg)

- Keep every cable away from sharp edges and screw heads, and off the converters.
- Carbon tubes conduct. No bare wire may touch them.
- Take the head wires through the front plate as in DQ-02.

![Three ways to stop a wire from pulling on its joint.](../figures/strain_relief.svg)

### Cover the cables

The braided sleeve protects cables that move or run past the edge of a plate. One size, 8 mm, does for all of them.

![Putting on the braided sleeve.](../figures/sleeve_fit.svg)

| Cables in one sleeve | Sleeves | Cut length | From | To |
| --- | ---: | ---: | --- | --- |
| Front leg: three servo leads | 2 | 180 mm | Where the leads meet at the hub | Just inside the middle bay |
| Back leg: three servo leads | 2 | 160 mm | Where the leads meet at the hub | Just inside the middle bay |
| Head, left window: screen, antenna servo, depth sensor | 1 | 170 mm | Behind the front end plate | Just inside the middle bay |
| Head, right window: screen, antenna servo, motion sensor | 1 | 170 mm | Behind the front end plate | Just inside the middle bay |
| Power switch: four wires | 1 | 220 mm | 20 mm behind the switch | 40 mm before the SWITCH pads |

1. Cut the sleeve and touch the cut ends with the hot soldering iron, so that they do not fray.
2. Put the sleeve on while one end of the cables is still free. For the depth sensor, that is before you fit its plug.
3. Slide on a 25 mm piece of 12 mm heat-shrink tube, the sleeve, and a second piece of tube. Push the sleeve together and it opens. Pass servo plugs through one at a time.
4. Pull the sleeve long until it lies close to the cables. Shrink one piece of tube over each end, half on the sleeve and half on the cables.
5. Put the cable ties on these two ends.
6. Swing the legs. The sleeve must not pull tight, or touch the linkage or the converters.

The lengths have a little to spare. Hold the sleeve along your own cables before you cut it.

## Connect the power switch

You need: power switch, 14 AWG and 26 AWG wire, 220 mm braided sleeve, heat-shrink tube, fuse holder with a 15 A fuse, XT60 plug and socket.

![Battery, fuse F1 and power switch.](../figures/battery_switch.svg)

1. Solder the four wires to the switch and cover each terminal with heat-shrink tube. NC stays empty.
2. Check with the meter: C and NO are connected only when the switch is on.
3. Put the braided sleeve over the four wires.
4. Fit the switch in its bracket (DQ-02).
5. Solder the other ends to the SWITCH pads, by name.
6. Make a short lead that goes between the battery and the robot: an XT60 for the battery, the fuse holder in the plus wire, and an XT60 for the PCB. Keep the fuse close to the battery.

You choose the switch: 19 mm, latching, with contacts rated for 15 A or more at 16.8 V DC. A rating for AC only does not count. The button is the only thing that switches the battery off.

A light is optional. It needs its own resistor and 12 mA or less at 3.3 V. The ESP32 drives it. If your switch has no light, leave the pads LED + and LED - empty.

| Light | Meaning |
| --- | --- |
| Steady | The robot is running |
| Slow blink | Battery low. Stop and charge it |
| Fast blink | Fault. Look in Studio |

### If the battery sits in the front

The front holder also takes the battery (DQ-02), but its own lead is too short. You then need an XT60 extension, 14 AWG. The way through the body is about 200 mm in the CAD. Measure it on your robot, with room for the bends, before you cut the wire: 250 to 300 mm is likely.

Use one battery only. Never connect two.

## Connect the leg servos

![Which servo goes to which channel.](../figures/servo_driver.svg)

Left and right are the robot's own. The lower drive servo is the one that sits low in the hub, and it goes on the lower channel number of each pair. Two servos are out of the row: the front right upper servo is on 15 and the back left hip servo on 14.

![Which way round the plug goes.](../figures/servo_plug.svg)

1. Label each servo lead at its plug, for example FL hip.
2. Push the plugs onto their channels, ground to GND and signal to PWM.
3. Swing every leg through its full range by hand. No lead may pull tight or get caught.

## Connect the receiver

You need: ExpressLRS receiver for 2.4 GHz with a serial output, four jumper leads with a socket at one end.

![Receiver wiring.](../figures/connect_receiver.svg)

1. Cut the other end off the jumper leads and solder them to the receiver. The PCB carries the names of the receiver's own pins, so TX goes to TX and RX to RX.
2. Push the sockets onto CRSF, by name. Tape the four together so that they stay in this order.
3. Fix the receiver away from the converters. Keep its antenna straight and clear of the carbon tubes.

### Step: Bind it to your transmitter

1. Connect USB. The light of the receiver must come on.
2. Set the serial output of the receiver to CRSF.
3. Bind it with your binding phrase.
4. Set Bind Storage to Persistent, so that it remembers the transmitter.

| Receiver light | Meaning |
| --- | --- |
| Solid | Connected |
| Slow blink | No transmitter found |
| Two blinks, then a pause | Waiting to bind |
| Fast blink | Wi-Fi mode |

## Connect the motion sensor

![Motion sensor on the GYRO plug.](../figures/connect_gyro.svg)

1. Solder four wires to VCC, GND, SCL and SDA of the sensor. Leave the other four holes empty.
2. Fit the plug. SDA and SCL cross over, because the two boards have them in another order.

![Direction of the motion sensor in the head.](../figures/motion_sensor_direction.svg)

3. Fit the sensor in its mount in the head (DQ-02). The chip faces the robot's left and the row of holes the rear.

Fit only this one motion sensor. The board has no place for another.

## Connect the screens

![Left screen on EYE 1, right screen on EYE 2.](../figures/connect_eyes.svg)

> **CAUTION** Compare the names on your own screens. Some have GND and VCC the other way round, and that destroys the screen. A cable from a V1.1B robot has another pin order. Change it first.

1. Move the address jumper on the back of one screen to 0x3D, and write RIGHT on that screen. The robot's right is on your left when you look at its face. Both plugs are on the same wires, so the address sets left and right, not the plug.
2. Solder the wires flat onto the screens, by name.
3. Fit the plugs: left screen to EYE 1, right screen to EYE 2.

## Connect fuse F2

You need: fuse holder with a 3 A fuse, 18 AWG wire, two cable ties.

![Fuse F2 between the 5 V regulator and 5VA IN.](../figures/connect_fuse.svg)

The amplifier and the antennas get their 5 V through fuse F2, from the same 5 V regulator as the ESP32.

1. Take the 3 A fuse out of its holder.
2. Solder a wire from OUT + of the 5 V regulator to the fuse holder, and from the fuse holder to 5VA IN +.
3. Solder a wire from OUT - of the 5 V regulator to 5VA IN -.
4. Tie the fuse holder to the bottom rail on the robot's right, in the rear part of the middle bay, where you can reach it from the side.
5. Leave the fuse out. DQ-05 tells you when to fit it, and only if the regulator passed its load test.

> **WARNING** With F2 fitted, USB also feeds the amplifier and the antennas, and a computer's USB port is not made for that. Take F2 out before you connect USB.

## Connect the sound

You need: amplifier, speaker, one 5-way plug housing, 22 AWG and 26 AWG wire.

![Amplifier on the AMP plug.](../figures/connect_sound.svg)

1. Join LRC, BCK, DIN, GND and 5VA to LRC, BCLK, DIN, GND and VIN. Leave SD and GAIN empty.
2. Join the speaker to + and - of the amplifier. Never connect a speaker wire to ground.

## Connect the antennas

> **WARNING** Never plug an unchanged antenna servo into the servo driver. Its middle pin carries 6.5 V, and the MG90S takes 6 V at most.

![Signal to the servo driver, power to the ANTENNAS plug.](../figures/connect_antennas.svg)

1. Plug a 150 mm extension lead onto each antenna servo.
2. At the free end, take the plus and ground contacts out of the plug. Lift the plastic tab over each contact and pull.
3. Push the four contacts into a 4-way housing: 5VA, GND, GND, 5VA. The left antenna takes the first two places.
4. Plug the signal of the left antenna onto channel 12 and of the right antenna onto channel 13, at PWM.

## Connect the depth sensor

The robot walks without this sensor and does not react to it. It is for your own experiments. DQ-04 shows how to switch it on.

The sensor takes its 3.3 V from the ESP32, like the screens. This needs an ESP32 board whose own 3.3 V regulator is rated for 800 mA or more (DQ-01).

You need: depth sensor module, one 6-way plug housing, 26 AWG wire.

![The six wires of the depth sensor.](../figures/connect_depth.svg)

### Step: Test the module

1. Look up your module. It must accept 3.3 V at VIN and use 3.3 V signals. Go by the names printed on it: the order of the pins can differ from the drawing.
2. Solder six thin wires to it, flat against the back of the board.
3. Feed 3.3 V into VIN and GND from the bench supply, with a limit of 0.2 A.
4. Measure SDA, SCL, INT and LPn against GND. Each must read 3.2 to 3.4 V.

If INT or LPn reads near 0 V, solder a 47 kilohm resistor from that pin to VIN and measure again. With any other reading, do not connect the module.

### Step: Connect it

1. Join the six wires to a plug housing in the order of the DEPTH plug, name to name. SCL and SDA cross over.
2. Push the plug onto DEPTH. Do this only when the USB test below tells you to.

## Test before first power

### Test on USB

Take fuse F2 out. Keep the battery, the bench supply and the DEPTH plug disconnected. Load the firmware first (DQ-04).

1. Connect USB. Studio must find the robot and show the motion sensor.
2. If the screens are switched on in the firmware, an eye must appear on each. Open LIVE > SCREENS. It must show SCREENS 2 / 2 ONLINE.
3. Set both eyes to full brightness and measure between 3V3 and GND of the PWR pads. It must stay above 3.2 V.
4. Unplug USB, push the DEPTH plug on and connect USB again. It must still read above 3.2 V.
5. Let it run for ten minutes. The eyes must not flicker, and the motion sensor must not drop out.
6. Feel the 5 V regulator. On USB alone it must stay cold.

| What you see | Look for |
| --- | --- |
| The ESP32 gets hot or USB drops out | A short circuit. Unplug at once |
| The ESP32 keeps restarting | A weak USB port or cable. Try another one |
| 3.3 V falls below 3.2 V with the DEPTH plug on | Pull the plug off again. Check the wires of the depth sensor, then the regulator on your ESP32 board |
| Motion sensor not found | SDA and SCL swapped, or an open joint |
| A screen stays dark | Pin order or a bad joint at that screen |
| Both screens show the same eye | Both have address 0x3C |
| The receiver stays dark | No 5 V at CRSF 5V |
| The receiver is connected, but Studio shows no sticks | TX and RX swapped |

### Checks before first power

1. Do the short circuit check again, with everything connected and fuse F2 out.
2. Plus and minus are right at the XT60, the 6.5 V converter, the 5 V regulator, the servo driver and the large capacitor.
3. Every servo is on its channel, the right way round. Channels 5 and 6 are empty. Channels 12 and 13 have only a signal wire.
4. IBUS, BUZZER, SONAR A, SONAR B, FEET, AUX I2C, SPARE IO and PWR are empty.
5. No bare wire can touch the PCB, a screw or a carbon tube.
6. The firmware is 0.8.32 or later, for V1.2B (DQ-04).
7. USB is unplugged.

Then follow the first power-up in DQ-05, with the bench supply.

## Pins and settings

You do not have to change any of these. They are in `platformio.ini`, for checking.

| Power | Value | Sensors, sound and screens | Value |
| --- | ---: | --- | ---: |
| `DOMINO_SERVO_RELAY_ENABLED` | 1 | `DOMINO_CURRENT_ADC_PIN` | 39 |
| `DOMINO_SERVO_RELAY_ACTIVE_LEVEL` | 1 | `DOMINO_CURRENT_ZERO_MV` | 1071 |
| `DOMINO_VOLTAGE_ADC_PIN` | 36 | `DOMINO_CURRENT_SIGN` | -1 |
| `DOMINO_VOLTAGE_DIVIDER_RATIO_MILLI` | 8000 | `DOMINO_IMU_MOUNT_HEAD` | 1 |
| `DOMINO_CURRENT_SENSOR_ENABLED` | 1 | `DOMINO_AUDIO_DIN_PIN` | 23 |
| `DOMINO_CURRENT_MICROVOLT_PER_AMP` | 28286 | `DOMINO_FACE_ENABLED`, with both screens fitted | 1 |

Never load firmware 0.8.31 or earlier here. It does not control the relay, and if it was built with sound, it switches the servo power on and off. The build `legacy-v11b` is for the older PCB V1.1B.

If you move an old robot over to this board, keep its servo calibration, as long as every servo stays on its channel and no horn was moved. Then check the battery reading against a meter, and the direction of the motion sensor (DQ-05).

## Wire list

This is every lead you connect, for looking up one wire. The leg servos are in the drawing of the servo driver. The same list, with the leg servos, is in `Domino-Wire-List-PCB-V1.2B.csv`.

<!-- SCHEDULE -->

### Battery and power switch

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| P1 | Battery + | Fuse F1 in | Battery + | 14 AWG |
| P2 | Fuse F1 out | XT60 + | Battery + | 14 AWG |
| P3 | Battery - | XT60 - | Battery - | 14 AWG |
| P4 | Power switch C | SWITCH C | Battery + | 14 AWG |
| P5 | Power switch NO | SWITCH NO | Battery + | 14 AWG |
| P6 | Power switch LED+ | SWITCH LED+ | Signal, 3.3 V | 26 AWG |
| P7 | Power switch LED- | SWITCH LED- | Ground | 26 AWG |

### Converter and servo driver

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| V1 | 6.5 V converter IN+ | Converter pads, battery + | Battery + | 14 AWG |
| V2 | 6.5 V converter IN- | Converter pads, battery - | Battery - | 14 AWG |
| V3 | 6.5 V converter OUT+ | Converter pads, 6.5 V + | 6.5 V | 14 AWG |
| V4 | 6.5 V converter OUT- | Converter pads, 6.5 V - | 6.5 V ground | 14 AWG |
| V5 | Servo driver V+ terminal | SERVO + | 6.5 V | 14 AWG |
| V6 | Servo driver GND terminal | SERVO - | 6.5 V ground | 14 AWG |

### Receiver

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| R1 | Receiver GND | CRSF GND | Ground | 26 AWG |
| R2 | Receiver 5V | CRSF 5V | 5 V | 26 AWG |
| R3 | Receiver RX | CRSF RX | Signal, 3.3 V | 26 AWG |
| R4 | Receiver TX | CRSF TX | Signal, 3.3 V | 26 AWG |

### Motion sensor

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| G1 | Motion sensor VCC | GYRO 3V3 | 3.3 V | 26 AWG |
| G2 | Motion sensor GND | GYRO GND | Ground | 26 AWG |
| G3 | Motion sensor SDA | GYRO SDA | Signal, 3.3 V | 26 AWG |
| G4 | Motion sensor SCL | GYRO SCL | Signal, 3.3 V | 26 AWG |

### Left screen

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| E1 | Left screen VCC | EYE 1 3V3 | 3.3 V | 26 AWG |
| E2 | Left screen GND | EYE 1 GND | Ground | 26 AWG |
| E3 | Left screen SDA | EYE 1 SDA | Signal, 3.3 V | 26 AWG |
| E4 | Left screen SCL | EYE 1 SCL | Signal, 3.3 V | 26 AWG |

### Right screen

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| H1 | Right screen VCC | EYE 2 3V3 | 3.3 V | 26 AWG |
| H2 | Right screen GND | EYE 2 GND | Ground | 26 AWG |
| H3 | Right screen SDA | EYE 2 SDA | Signal, 3.3 V | 26 AWG |
| H4 | Right screen SCL | EYE 2 SCL | Signal, 3.3 V | 26 AWG |

### Depth sensor

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| D1 | Depth sensor VIN | DEPTH 3V3 | 3.3 V | 26 AWG |
| D2 | Depth sensor GND | DEPTH GND | Ground | 26 AWG |
| D3 | Depth sensor SDA | DEPTH SDA | Signal, 3.3 V | 26 AWG |
| D4 | Depth sensor SCL | DEPTH SCL | Signal, 3.3 V | 26 AWG |
| D5 | Depth sensor INT | DEPTH INT | Signal, 3.3 V | 26 AWG |
| D6 | Depth sensor LPn | DEPTH LPn | Signal, 3.3 V | 26 AWG |

### 5 V for the amplifier and antennas

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| A1 | 5 V regulator OUT+ | Fuse F2 in | 5 V | 18 AWG |
| A2 | Fuse F2 out | 5VA IN + | 5 V, after fuse F2 | 18 AWG |
| A3 | 5 V regulator OUT- | 5VA IN - | Ground | 18 AWG |

### Sound

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| M1 | Amplifier LRC | AMP LRC | Signal, 3.3 V | 26 AWG |
| M2 | Amplifier BCLK | AMP BCK | Signal, 3.3 V | 26 AWG |
| M3 | Amplifier DIN | AMP DIN | Signal, 3.3 V | 26 AWG |
| M4 | Amplifier GND | AMP GND | Ground | 22 AWG |
| M5 | Amplifier VIN | AMP 5VA | 5 V, after fuse F2 | 22 AWG |
| M6 | Amplifier OUT+ | Speaker + | Speaker, no ground | 22 AWG |
| M7 | Amplifier OUT- | Speaker - | Speaker, no ground | 22 AWG |

### Antennas

| No. | From | To | Carries | Wire |
| --- | --- | --- | --- | --- |
| N1 | Left antenna signal | Channel 12 PWM | Signal, 3.3 V | Servo lead |
| N2 | Left antenna plus | ANTENNAS 5VA | 5 V, after fuse F2 | Servo lead |
| N3 | Left antenna ground | ANTENNAS GND | Ground | Servo lead |
| N4 | Right antenna signal | Channel 13 PWM | Signal, 3.3 V | Servo lead |
| N5 | Right antenna plus | ANTENNAS 5VA, second pin | 5 V, after fuse F2 | Servo lead |
| N6 | Right antenna ground | ANTENNAS GND, second pin | Ground | Servo lead |

<!-- /SCHEDULE -->
