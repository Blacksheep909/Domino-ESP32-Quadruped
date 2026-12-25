---
docno: DQ-04
title: Software and Operation
version: Studio 0.5.10, firmware 0.8.32
file: Domino-DQ-04-Software-and-Operation-Studio-0.5.10
date: 2026-12-25
applies: Install Domino Quadruped Studio, load the firmware, set up the radio and drive the robot.
cover: fig_robot_iso
---

## Install the software

You need a computer with Windows, macOS on Apple silicon or Linux, a USB data cable and a compatible 2.4 GHz ExpressLRS transmitter (DQ-01). This guide uses the RadioMaster Boxer as the example.

Load the firmware and set up the radio from this guide. Calibrate the robot with DQ-05 before you drive it.

The pictures of Studio were taken with a simulated robot. Your port, voltage and firmware version will differ. The red numbers in a picture match the numbered steps below it.

### Domino Quadruped Studio

Domino Quadruped Studio is the desktop app for the robot. The guides call it Studio. It loads the firmware, calibrates the robot and has a simulator you can drive without any hardware.

Download it from `github.com/Blacksheep909/Domino-ESP32-Quadruped/releases/latest`. The files are under Assets.

### Windows

1. Download the file ending in `-Windows-x64.exe` and run it.
2. Open Domino Quadruped Studio from the Start menu.
3. When a new version is out, click RESTART & UPDATE in the banner.

### Mac

1. Download the file ending in `-macOS-arm64.dmg`, open it and drag the app into Applications.
2. The first time, right-click the app and choose Open. If macOS still blocks it, go to System Settings > Privacy & Security and click Open Anyway.
3. If macOS says the app is damaged, delete it and download it again from the page above.

### Linux

1. Download the file ending in `-Linux-x86_64.AppImage`. In its properties, allow it to run as a program, then open it. If it does not start, use the `.tar.gz` instead: unpack it and run the program inside.
2. Install PlatformIO (below). On Linux, Studio needs it to find the robot's USB port.
3. For a new version, download the new file from the page above. Studio does not look for updates on Linux.

### PlatformIO

Studio uses the free program PlatformIO to load the firmware. Install it once, then close Studio and open it again.

- Windows: install Visual Studio Code, open its Extensions page, install PlatformIO IDE and wait until it says it is finished.
- Mac: run `brew install platformio` in a terminal.
- Linux: install Visual Studio Code and PlatformIO IDE, as on Windows. If the USB port cannot be opened, add yourself to the group `dialout` and log in again.

In the firmware window, PlatformIO must show READY.

## Try the simulator

Learn the controls here before you risk the real robot.

![The simulator.](../figures/studio_sim.png)

1. Studio opens in SIMULATION. LIVE, beside it, is for the real robot.
2. Click this button to stand the robot up or sit it down. The button next to it, LEVEL, tilts the body. RIDE HEIGHT changes the height.
3. Under WALK, choose STAND, CAREFUL or TROT.
4. TUNE opens the settings of the walk.

To drive with the real sticks, connect the transmitter with a USB data cable and put it in USB joystick (HID) mode. A gamepad or the keyboard also works.

Example, RadioMaster Boxer: plug in the cable and choose USB Joystick on the radio's screen.

A USB port or cable that only charges does not work. Studio recognizes common RadioMaster and Jumper radios and radios that identify themselves as EdgeTX or OpenTX. It may treat another radio as an ordinary gamepad. In that case, set the axes and buttons with MAP, next to COMMAND in the list on the right.

> **NOTE** The transmitter's USB connection drives only the simulator. It drives the real robot over the ExpressLRS radio link.

| Key | Does |
| --- | --- |
| Space | Stand or sit |
| T | Level or tilt |
| G | Stand, careful walk, trot |
| R | Reset the robot |
| ? | Open the help |

## Load the firmware

Put the robot on a stand with its feet clear, and disconnect its power. Connect the ESP32 to the computer over USB, then click UPLOAD FW at the top of Studio.

![The firmware window.](../figures/studio_firmware.png)

1. Click BUILD & VALIDATE. The first time can take several minutes, because Studio downloads its build tools.
2. Wait for "Package ready".
3. Choose the port of the ESP32. If it is not in the list, click REFRESH PORTS.
4. Hold the BOOT button on the ESP32 and tick the box.
5. Click UPLOAD TO ESP32. Let go of BOOT when the log says it is connecting.

Wait for the success message. If it fails, read the last lines of the DEPLOYMENT LOG and see Fault finding in DQ-05.

This loads the firmware for the PCB V1.2B. Before every upload, switch the robot off and take fuse F2 out: USB would also feed the amplifier and the antennas.

Updating the firmware later keeps your calibration. Export a copy first anyway: LIVE > CALIBRATION > REVIEW > EXPORT ROBOT'S PROFILE.

### Switch on the eyes and antennas

The sound works from the start. The eyes and the antennas are off until you switch them on. Do this once they are connected (DQ-03).

1. Download the project from GitHub.
2. Open its folder in a terminal and run the command below. On Windows, use the PlatformIO terminal of Visual Studio Code.

```
pio run -e esp32dev-face -t upload
```

3. If an eye is upside down, open `platformio.ini`, find `[env:esp32dev-face]` and add `-DDOMINO_FACE_LEFT_FLIP=1` or `-DDOMINO_FACE_RIGHT_FLIP=1` under its `build_flags`. Run the command again.

From then on, use this command for every update. UPLOAD FW in Studio installs the version without eyes and antennas.

### Switch on the depth sensor

This is an experiment. The firmware reads the sensor five times a second and sends out the nearest distance. Studio does not show it, and the robot does not react to it. So far it has only been tested with a simulated sensor.

Load it from the project folder with the robot on the stand and its power off:

```
pio run -e esp32dev-depth -t upload
```

If the sensor is missing or keeps failing, the firmware switches it off and the robot carries on. To go back, run the command with `esp32dev`.

## Connect Studio to the robot

Use USB only while the robot has no other power. When the robot runs on its own power, connect over Wi-Fi with the USB cable unplugged. DQ-05 shows how.

Connect the ESP32 over USB. In Studio click LIVE, then PAIR ROBOT.

![The pairing window.](../figures/studio_pair.png)

1. Set ADAPTER TYPE to DOMINO ESP32.
2. Click USB. For Wi-Fi, click WI-FI instead.
3. Click SEARCH FOR ADAPTERS.
4. Click the robot in the list. Check the name and the firmware version on the right.
5. Click CONNECT READ-ONLY. Close the window when it says it is connected.

Connecting does not move anything. "Read-only" is only about this step: you can still change settings and calibrate afterwards.

![The connection on the LIVE page.](../figures/studio_live.png)

1. PAIR ROBOT has changed to MANAGE LINK. Click it to disconnect.
2. The battery voltage. On USB alone there is none.
3. The radio link from the transmitter to the robot.
4. The link between Studio and the robot.

E-STOP at the top switches the servo power off, and the legs go limp. It works only while Studio is connected, and the robot stays off until you restart it. Keep the power switch within reach as well.

HOLD TO ARM and MANUAL CONTROL drive the robot from the computer. These guides use the transmitter instead.

## Set up the radio

### Bind the receiver

Give the receiver and the transmitter the same binding phrase. Each one has its own Wi-Fi network and a settings page that opens in a browser. After that they connect by themselves whenever both are on. You need a phone or a computer with Wi-Fi.

Choose a phrase of at least 8 letters and numbers that differs from those of other pilots near you. Type it exactly the same on both, including capital letters.

> **CAUTION** Disconnect the battery and the bench supply. Power the robot from USB only, and do not arm it.

![Setting the binding phrase. This is a simplified drawing of the ExpressLRS 4 page, not a screenshot.](../figures/bind_wifi.svg)

Do the four steps for the receiver first, then for the transmitter.

| | Receiver | Transmitter |
| --- | --- | --- |
| Start Wi-Fi | Switch the transmitter off, then plug in the robot's USB cable. Wait about 60 seconds until the light blinks very fast. A coloured light pulses green instead. | Switch it on and open the ExpressLRS script. Select WiFi Connectivity > Enable WiFi. |
| Network | ExpressLRS RX | ExpressLRS TX |
| Password | `expresslrs` | `expresslrs` |
| Address | `http://10.0.0.1` | `http://10.0.0.1` |
| Page, version 4 | Binding | Binding |
| Page, version 3 | Model | Options |

1. Start Wi-Fi. On the RadioMaster Boxer, the script is under SYS > Tools > ExpressLRS.
2. Join the network on your phone or computer. If it warns that there is no internet, stay connected. Close any login page that opens by itself.
3. Open the address in the browser. In the menu, open the page from the table. Leave Binding storage on Persistent (receiver only) and type the phrase.
4. Click SAVE, then Reboot. If Reboot does not appear, switch the device off and on.

The top of the page shows the version (Firmware Rev.). It must start with the same number on both: 4.1 works with 4.0, but not with 3.6. If the numbers differ, update one of them first. Both must also be set to the same region (regulatory domain).

When both have the phrase, switch the transmitter off and on. Then unplug the robot's USB cable and plug it in again. The receiver light must become solid. If the receiver finds no transmitter for about a minute, it goes back to Wi-Fi mode and needs another restart.

If the network does not appear, the device may have joined your home Wi-Fi. Connect to your home Wi-Fi and open `http://elrs_rx.local` for the receiver or `http://elrs_tx.local` for the transmitter.

The official guides show every screen: [expresslrs.org/quick-start/webui](https://www.expresslrs.org/quick-start/webui/) and [expresslrs.org/quick-start/binding](https://www.expresslrs.org/quick-start/binding/).

Then connect Studio over USB and open LIVE > DIAGNOSTICS. Leave the robot unarmed. Scroll to CRSF / ELRS CONTROLLER.

![A good radio link in Studio, taken with a simulated robot.](../figures/studio_elrs.png)

1. This says GOOD. It changes when you switch the transmitter off.
2. LINK QUALITY is close to 100 % with the transmitter beside the robot.
3. FAILSAFE says CLEAR.

### Set the channels

Make a new model on the transmitter, in mode 2, with the channels below. The robot receives them over the ExpressLRS radio link, so the transmitter does not need USB for this.

SA, SB, SC, SD and SH are the switch names on the RadioMaster Boxer, our example. On another transmitter, use any switch of the same type and keep the channel numbers.

| Channel | Name in Studio | Control | Type |
| --- | --- | --- | --- |
| CH1 | ROLL | Right stick, left and right | Stick |
| CH2 | FORWARD | Right stick, up and down | Stick |
| CH3 | HEIGHT | Left stick, up and down | Stick |
| CH4 | TURN | Left stick, left and right | Stick |
| CH5 | STAND | SA | Switch |
| CH6 | AUX 1 | SB | 3-position switch |
| CH7 | GAIT | SC | 3-position switch |
| CH8 | TILT | SD | Switch |
| CH9 | CH 9 | SH | Button that springs back |

Set each one to its full range, -100 to +100, with up = -100 and down = +100 for the switches.

Open LIVE > DIAGNOSTICS in Studio and scroll to CRSF CHANNELS. Move each control and check that the right channel moves.

![The radio channels in Studio. ROLL to TILT are CH1 to CH8.](../figures/studio_channels.png)

The switches must give these values:

| Switch | Up | Middle | Down |
| --- | --- | --- | --- |
| SA | Below 1400 | - | Above 1600 |
| SB | Below 1650 | Below 1650 | 1750 or more |
| SC | Below 1300 | 1300 to 1700 | Above 1700 |
| SD | Below 1400 | - | Above 1600 |

If a switch works backwards, reverse that channel on the transmitter.

Last, open LIVE > EMOTES and check that EMOTE SWITCH is CH9 (see Emotes). On any of CH5 to CH8, a mode switch would also set off emotes.

## Drive the robot

> **WARNING** Finish DQ-05 before you drive on the floor. Keep hands, hair and cables out of the legs while the robot has power.

| Switch | Up | Middle | Down |
| --- | --- | --- | --- |
| SA | Lie down, then servo power off | - | Servo power on, then stand up |
| SC | Stand still | Careful walk | Trot |
| SD | Normal | - | Tilt the body |
| SB | Normal | Normal | Learned walk |

### Start and stop

1. Put all switches up and centre the sticks.
2. Put the robot on a flat floor with space around it.
3. Check that USB is unplugged. Connect the power and switch the robot on. It stays lying down, and the servos have no power yet.
4. When the light of the power switch is steady, move SA down. Without a light, wait ten seconds first. The relay clicks and the robot stands up. If SA was already down, move it up first.

To finish:

1. Centre the sticks and move SC and SB up.
2. Move SA up. The robot lies down, and the relay switches the servo power off.
3. Switch it off and disconnect the power.

Centre the sticks each time you change mode. The robot moves slowly from one mode to the next.

### What the sticks do

| Stick | Standing | Tilt (SD down) | Walking |
| --- | --- | --- | --- |
| Left, up and down | Body height | Body height | Body height |
| Left, left and right | - | Turn the body | Turn on the spot |
| Right, up and down | - | Lean forward and back | Walk forward and back |
| Right, left and right | - | Lean left and right | Careful walk: steer. Trot: sidestep, or steer while walking forward |

Body height goes from 220 to 280 mm.

### Walking modes

- The careful walk moves one leg at a time. Use it for the first walks.
- The trot moves two opposite legs at a time and is faster.
- The learned walk was trained in simulation. It balances using the motion sensor. Use it only after the sensor has passed its test in DQ-05.

### Use the learned walk

1. Stand the robot up with SA and leave SD up.
2. Move SB fully down.
3. Drive with gentle stick movements.
4. Move SB up to return to a normal stand.

It only starts when the robot has finished standing up and the radio and motion sensor are working. It stops by itself if the robot tips over or the sensor fails. Move SB up to clear the fault.

### If the radio drops out

The robot stops walking after a quarter of a second without a signal, and lies down after one second. Then the servo power goes off. When the signal returns, move SA up and down again to stand up.

To stop the robot at once, use the power switch or pull the power plug. The legs then go limp.

### The light of the power switch

Skip this if your switch has no light. Studio shows the same: the voltage and any fault.

| Light | Meaning |
| --- | --- |
| Off | Starting up |
| Steady | Running |
| Slow blink | Battery below 14.0 V. Lie the robot down and charge the battery |
| Fast blink | Fault. Look in Studio |

Studio shows the voltage and the current. The current is only for reading. It does not stop the robot.

## Change how it walks

Change the walk in TUNE and test it in the simulator. Then connect to the robot, leave it lying down with SC up, and open LIVE > GAITS. Scroll to DRAFT VS ROBOT.

![Sending a walk to the robot.](../figures/studio_gaits.png)

1. Click REQUEST ROBOT PROFILE. The table compares your settings with those on the robot.
2. Click APPLY DRAFT TO ROBOT and wait until it is saved. REVERT ROBOT puts the previous walk back.

Test with the careful walk first.

## Emotes

Press SH while the robot is standing to play an emote, a small movement of the body with a sound. There are five: curious, happy, bow, look and shy.

Change the settings in LIVE > EMOTES.

![Emotes and sounds.](../figures/studio_emotes.png)

1. Click READ FROM ROBOT first.
2. Set EMOTE SWITCH to the channel of the button, CH9. Then change what you like.
3. Click SAVE TO ROBOT.

Further down the page, PREVIEW plays an emote on the 3D model and ON ROBOT plays it on the robot.

## Eyes

The eyes blink, look around, follow the sticks and close when the robot lies down. Change them in LIVE > SCREENS.

![Settings of the eyes.](../figures/studio_screens.png)

1. Click READ FROM ROBOT first.
2. Choose the eye style, the brightness and what the eyes do. EYES, TELEMETRY and OFF at the top choose what the screens show.
3. Click SAVE TO ROBOT.

BATTERY EYE chooses the eye that shows the battery. LOW WARNING is the level at which it starts to flash.
