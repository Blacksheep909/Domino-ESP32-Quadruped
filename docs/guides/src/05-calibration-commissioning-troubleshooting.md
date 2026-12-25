---
docno: DQ-05
title: Calibration and First Power-Up
version: PCB V1.2B, firmware 0.8.32
file: Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B
date: 2026-12-25
applies: Test the robot one stage at a time, calibrate the legs and take the first steps.
cover: fig_leg_assembled
---

## Before you start

Finish DQ-02 and DQ-03, and load the firmware from DQ-04. Leave fuse F2 out of its holder until this guide tells you to fit it. Work through this guide in order, and stop if something does not behave as described.

You need a stand that holds the body with all four feet clear, a bench supply with an XT60 lead, a multimeter, your ExpressLRS transmitter and a computer with Domino Quadruped Studio (DQ-04). Switch names such as SA are those on the RadioMaster Boxer, our example. On another transmitter, use the switches you assigned in DQ-04.

The pictures of Studio were taken with a simulated robot, so your values will differ. The red numbers in a picture match the numbered steps below it.

> **WARNING** The servos are strong enough to break parts and hurt fingers. Keep hands, hair and cables out of the legs while the robot has power. Keep the switch and the XT60 plug within reach. Pulling the plug cuts all power.

### One supply at a time

The ESP32 gets its 5 V from USB or from the robot, never from both. While USB is connected, keep fuse F2 out: USB would also feed the amplifier and the antennas.

| What you do | Supply | Studio connects over |
| --- | --- | --- |
| Load firmware, test the radio, the motion sensor and the screens | USB | USB |
| Calibration and all tests on the stand | Bench supply at the XT60 | Wi-Fi, with USB unplugged |
| Walking on the floor | Battery, only after "Before you connect a battery" | Wi-Fi, with USB unplugged |

## First power-up

### Step: Test the ESP32 on USB

1. Disconnect the bench supply and connect the ESP32 over USB.
2. In Studio, click LIVE, then PAIR ROBOT, and connect over USB (DQ-04).
3. Studio shows the firmware version. If it does not connect, see Fault finding.

### Step: Test the radio

1. Switch on the transmitter with SA, SB, SC and SD up.
2. Open LIVE > DIAGNOSTICS and scroll to CRSF CHANNELS. Check that every stick and switch moves the right channel (DQ-04).
3. Switch the transmitter off. CRSF / ELRS drive on LIVE > COMPARE must no longer say CONNECTED. Switch it on again.

If the receiver gets no power from USB, unplug USB. Do this test over Wi-Fi once the robot has its own power.

### Step: Test the motion sensor

Open LIVE > COMPARE and look at BODY POSE. The column MEAS is what the motion sensor measures.

![Body pose in Studio.](../figures/studio_pose.png)

1. Keep the robot level. ROLL and PITCH under MEAS must be close to zero.
2. Lean the robot to its right, then lower its nose. The numbers and the 3D model must follow each movement the right way.

If a movement goes the wrong way, open LIVE > SENSORS and find GUIDED IMU CALIBRATION.

![The direction of the sensor that the firmware expects.](../figures/studio_imu_axes.png)

1. The board must sit with its X arrow forward, its chip to the robot's left and its row of holes to the rear (DQ-03).
2. With the robot level, RAW AY must be close to -1 g, and RAW AX and RAW AZ close to 0. If another axis shows 1 g, the board is turned.

CAPTURE LEVEL only changes what this page shows. It does not change the robot.

Do not use the learned walk until this test passes.

### Step: Set up Wi-Fi

This lets Studio talk to the robot without the USB cable. You need your own Wi-Fi network, the project folder and PlatformIO (DQ-04). These steps are for Windows. Run the commands in the PlatformIO terminal of Visual Studio Code.

1. Copy `src/live_robot_secrets.example.h` to `src/live_robot_secrets.h`.
2. Open the copy. Fill in the name and password of your network, and make up a link key of at least 16 characters.
3. In the same file, set `DOMINO_LIVE_BLUETOOTH_ENABLED` to 0. Save it, and never share it.
4. Disconnect the bench supply and connect USB. In the project folder, run:

```
pio run -e esp32dev-face -t upload
pio device monitor
```

Without eyes and antennas, use `esp32dev` instead of `esp32dev-face`.

5. Press the EN button on the ESP32. Write down the address it prints, for example 192.168.1.123. Close the window.
6. Tell Studio the address and the link key. Use your own values:

```
setx DOMINO_ROBOT_WIFI_HOST "192.168.1.123"
setx DOMINO_ROBOT_LINK_KEY "your-link-key"
```

7. Close Studio and open it again. Click LIVE, then PAIR ROBOT. Choose DOMINO ESP32 and WI-FI, search, click the robot and connect.
8. Studio must show the firmware version. Then unplug USB.

Your router may give the robot another address later. If Studio stops finding it, repeat steps 4 to 7.

From now on, load firmware from this project folder with the command above. UPLOAD FW in Studio would install a version without Wi-Fi.

### Step: Switch on the bench supply

1. Put the robot on the stand, feet clear.
2. Switch on the transmitter with all its switches up.
3. Run through the checks at the end of DQ-03 once more. Unplug USB.
4. Set the bench supply to 15 V with a limit of 1.5 A. Connect it to the XT60 with the power switch off.
5. Switch on and connect Studio. The light of the power switch, if it has one, must become steady. The legs stay loose, because the relay is off.
6. Compare the voltage in Studio with the multimeter at the XT60. If they differ by more than 0.2 V, see Correct the battery reading.

Switch off at once if anything smells or gets hot, or if the supply goes into its current limit. Find the fault. Do not raise the limit.

## Calibrate the legs

Every robot needs its own calibration, because servo horns only fit in steps. For each of the 12 joints you set the centre, the direction and the limits. The robot stores them itself.

Hip, lower and upper are the names of the servos in DQ-02. The lower drive servo turns the upper leg, and the upper drive servo turns the drive arm.

### Step: Start a jog session

Put the robot on the stand, feet clear. Before you switch it on, move each leg by hand and see where parts touch. You need that for the limits.

Switch the robot on with USB unplugged, connect over Wi-Fi and open LIVE > CALIBRATION. The steps are on the left of the page.

A new robot shows the yellow message "Robot is running its built-in baseline, not a saved profile". It goes away when you save.

![Step 1, SAFETY.](../figures/studio_cal_start.png)

1. Tick the box.
2. Click START JOG SESSION. The relay clicks. Only the joint you select has power, and it moves slowly.

The first time, measure between V+ and GND at the screw terminal of the servo driver. It must be 6.5 V.

### Step: Select a joint

![Step 2, SELECT JOINT. The numbers are the channels of the servo driver.](../figures/studio_cal_select.png)

1. Click a joint. It moves to its centre. Check that the right joint of the right leg moves.
2. If another joint moves, its plug is on the wrong channel. Switch off and move the plug. Leave EDIT CHANNEL MAP alone unless you wired the channels differently on purpose.

### Step: Set the centre and the direction

![Step 3, SET NEUTRAL.](../figures/studio_cal_neutral.png)

1. Click the NEUTRAL TRIM buttons until the joint stands like the one in the 3D model. ZERO OFFSET shows the same value. Every joint starts at zero.
2. Test the direction with the buttons at 3. If the joint turns the opposite way to the model, change DIRECTION.
3. TEMPORARY TEST JOG moves the joint up to 10 degrees either way to try it. It is not saved. Click its NEUTRAL button when you are done.

If you have to change the trim by more than about 8 degrees, switch off, take the horn off and move it by one tooth.

### Step: Set the limits

![Step 4, SET LIMITS.](../figures/studio_cal_limits.png)

1. MINIMUM is how far the joint may turn one way from its centre.
2. MAXIMUM is how far it may turn the other way.

Set both limits so that the joint stops before any part touches. The hips can go to 30 degrees at most. Leave a limit as it is if nothing touches.

### Step: Save

![The buttons at the top of the page.](../figures/studio_cal_save.png)

1. RELOAD FROM ROBOT reads what the robot has stored.
2. DISCARD CHANGES throws your changes away.
3. SAVE TO ROBOT stores them. Studio lists the changes and asks once more. Wait for "Saved to the robot and checked".

Nothing changes on the robot until you save. Save after each joint, then select the next one, until all 12 are done.

Last, open step 5, REVIEW. Compare the table with the robot and click EXPORT ROBOT'S PROFILE. Keep the file. IMPORT FILE... loads it again.

If the Wi-Fi link drops, the robot switches all servos off. Connect again and start a new jog session. When you leave the calibration page, the servo power goes off and the legs go loose.

### Step: Check the stance

1. With the robot still on the stand, move SA down. The relay clicks, the legs go to the lying-down position and then stand in the air. The first movement can be quick.
2. Look at it from the front and the side. The legs must match left to right, and the body must be level.
3. Correct the hips first, then the upper and lower joints, with small trims.
4. Move SA up and down a few times. The legs must fold and unfold smoothly, without kicking sideways.

Stop and check the horn and the channel if a servo buzzes while standing, a leg hits a stop, or one leg needs far more trim than the others.

### Step: Switch on the accessories

Do this only if your 5 V regulator passed the load test in DQ-03. If it did not, leave F2 out: the robot then has no sound and no antennas.

1. Switch the robot off and disconnect the supply. Wait a minute.
2. Fit fuse F2, 3 A.
3. Connect the bench supply again and switch on.
4. Measure between + and - of 5VA IN. It must be 5.0 V.
5. Stand the robot up and press SH. The emote must play with its sound, and both antennas must move.
6. While the robot stands and moves, measure between 5V and GND of the ESP32. If it falls below 4.75 V, stop and take F2 out. The LM2596 gets only 6.5 V and may not hold 5 V under load.
7. After ten minutes, measure the temperature of the chip on the LM2596 module. From 85 °C on, switch off and take F2 out.

## First steps

### Step: Test every mode on the stand

1. Stand the robot up in the air with SA.
2. Change the height with the left stick.
3. Move SD down and tilt the body with the sticks. Move SD up again.
4. Move SC to the middle and try the careful walk. Then try the trot.
5. While it walks in the air, switch the transmitter off. The legs must stop and fold, and the relay must switch off. Switch the transmitter back on, centre the sticks, and move SA up and down to carry on.

If the supply goes into its current limit while several legs move, switch off and stop there. Do not raise the limit.

### Step: Before you connect a battery

A bench supply limits a fault. A battery does not. So finish every check in this table on your robot first.

| Check | Passed when |
| --- | --- |
| Short circuits and voltages (DQ-03) | Every value is as described |
| 5 V regulator under load (DQ-03) | 4.9 V or more, chip below 85 °C. If not, F2 stays out |
| 5 V while the robot moves | Never below 4.75 V at the ESP32 |
| Battery reading | Within 0.2 V of the meter, at 15 V and at 13 V |
| Current reading | Rises when the robot stands up |
| Relay | Off after switching on, off when the radio is lost |
| Legs | All modes run on the stand for ten minutes. Nothing touches the battery holder |
| Heat | You can touch the 6.5 V converter, the relay, the current sensor and the servo driver's terminal |
| Fuse F1 | 15 A, fitted in the plus wire close to the battery |

### Step: Walk on the floor

> **WARNING** The PCB has no fuse, so never leave out the lead with fuse F1. Stay with the robot while the battery is connected, and unplug it when you stop.

1. Choose a flat floor with about two metres of free space. Have a second person ready to pull the power plug.
2. Let the robot lie on the floor, then stand it up with SA. Let it stand for a minute and feel the servos. Warm is fine, hot is not.
3. Walk slowly with the careful walk. Try forward, back and turning.
4. Try the trot when the careful walk is steady.
5. Try the learned walk (SB down) last, and only if the motion sensor passed its test.
6. Rest the robot every few minutes. Feel the servos, the 6.5 V converter, the relay and the XT60. Stop if one is too hot to touch.
7. Check the screws. Retighten anything that has worked loose.

## Fine adjustments

### Adjust the stick response

Open LIVE > CALIBRATION, step 5, REVIEW, and scroll down to MOTION RESPONSE. Click READ ROBOT first.

![The speed limits.](../figures/studio_cal_response.png)

1. Lower a value for softer movement. Raise TILT CENTER DEADBAND if the body moves with the sticks centred. The graph above shows how quickly the body follows the stick.
2. Click SAVE TO ROBOT. The robot refuses while it walks or during a jog session.

### Correct the battery reading

1. Measure the voltage at the XT60 with a multimeter, and note the voltage in Studio over Wi-Fi.
2. Divide the multimeter voltage by the Studio voltage and multiply by 1000000. For example, 16.0 / 15.8 x 1000000 = 1012658.
3. Put that number after `DOMINO_VOLTAGE_CALIBRATION_PPM=` in `platformio.ini`, disconnect the bench supply, and load the firmware over USB from the command line (DQ-04).

## Fault finding

| Problem | What to check |
| --- | --- |
| Studio does not find the robot over Wi-Fi | Computer and robot on the same network. Address and link key the same in Studio and in the firmware. |
| Studio does not find the ESP32 over USB | Use a USB data cable, not a charge-only one. Click REFRESH PORTS. Close any other program using the port. |
| Firmware upload fails | Hold BOOT while it connects. Unplug the cable, plug it back in and try again. |
| Receiver light stays off | It has no power. Its 5 V comes from the CRSF plug. |
| Receiver blinks twice, pauses, repeats | It is waiting to bind. Bind it, and set Bind Storage to Persistent. If it stays like this, remove all power including USB, wait until the light goes out and try again. |
| Receiver light is solid but no channels move | Receiver TX goes to GPIO16. Its output must be set to CRSF. |
| No servo moves | Move SA up, wait a second and move it down. The relay must click. Then measure 6.5 V at the servo driver. No click: check the radio in Studio. |
| Servos twitch, or the ESP32 restarts | The bench supply is in its current limit, or a power wire is loose. Test with one leg connected. |
| One joint moves the wrong way | Check its channel first, then change DIRECTION. Do not correct it with trim. |
| The wrong joint moves | Servo plugged into the wrong channel. Lower and upper of one leg are easy to swap. |
| Both eyes stay dark | The face must be switched on in the firmware (DQ-04). Check 3.3 V at the screens, then SDA and SCL. |
| One eye stays dark | Its address is wrong, or a solder joint is open. The left screen is 0x3C and the right one 0x3D. |
| The eyes work but the motion sensor drops out | A loose sensor wire, or 3.3 V too low with the screens on. Unplug the screens and test again. |
| The body leans when standing | Trim the hips, then the other joints. |
| Tilt goes the wrong way | Check the direction of all joints, then the direction of the motion sensor. |
| The learned walk does not start | Stand fully up, with SD up. Check the radio and the motion sensor in Studio. Move SB up and down again. |
| The robot lies down by itself | The radio signal was lost. Check the transmitter battery and the receiver antenna. |
| Power fault in Studio | The battery is below 12.8 V. Charge it. |
| Studio shows a far too high battery voltage | Resistor R3, 10 kilohm, is missing or not soldered well (DQ-03). |
| Studio shows about 5/8 of the battery voltage | The firmware is for another board. Load 0.8.32 or later (DQ-04). |
| The robot is dead with the battery connected | Fuse F1, then the power switch. |
| The ESP32 restarts when a sound plays or an antenna moves | Take F2 out. The 5 V regulator cannot carry them (DQ-03, load test). |
| No sound | Fuse F2, 5.0 V at 5VA IN, then the AMP plug. |
| An antenna does not move | Switched on in the firmware (DQ-04). Fuse F2. Signal wire on channel 12 or 13. |
| The calibration is gone | Import your exported file and click SAVE TO ROBOT. A normal firmware update keeps it, but erasing the whole chip does not. |
