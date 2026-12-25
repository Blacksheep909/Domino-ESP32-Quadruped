# Limits and first-use checks

> Design-checked, not yet bench-tested. The values are calculated or from data sheets. Do the checks at the end before you connect a battery.

## Limits

| Item | Limit |
|---|---|
| Servo current | **10 A, set by the KY-019 relay contact.** Wider copper does not raise it |
| SZBK07 | 20 A is a seller claim, not verified |
| ACS712 module | 30 A type. Its terminals are the weak point |
| PCA9685 board | No current rating found for its terminal or thin copper |
| LM2596 5 V | Feeds everything on 5 V. Not proven for the full load: see [The 5 V supply](#the-5-v-supply) |
| 5VA IN | Fed from the LM2596 output through fuse F2, 3 A. Never from another regulator |
| 3.3 V | Comes from the ESP32 board. Allow about 0.5 A for everything outside it |
| Fuses | **None on this board.** F1, 15 A, goes in the battery lead. F2, 3 A, goes in the wire to 5VA IN |
| Copper | Designed for **2 oz**. Temperature figures are for open air; a closed body runs hotter |

## The 5 V supply

One LM2596 module makes all the 5 V from the 6.5 V. Each number is marked as data sheet, estimate or calculated.

### What the data sheet says

From Texas Instruments SNVS124G. Your module can carry a chip of another make.

| Item | Value | Condition |
|---|---|---|
| Rated load | 3 A | With enough input voltage and cooling |
| Input for a 5 V output | 7 V or more | 5 V version, 0.2 to 3 A. onsemi asks for 8.5 V. Most modules carry the adjustable version, which has no 5 V figure of its own |
| Input minus output needed, typical | 0.92 V at 1 A, 1.28 V at 3 A | Chip at 25 °C, output 50 mV low, 33 µH coil |
| Switch current limit | 3.6 / 4.5 / 6.9 A, min / typical / max | **Peak current in the chip's switch**, 25 °C, feedback pin at 0 V. 3.4 to 7.5 A over temperature |
| Chip temperature | 125 °C at most in use, 150 °C absolute limit | |

**The switch current limit is not an output rating.** Do not plan a load by it.

### What the robot needs

| Load on 5 V (estimate) | Walking | Peak, antennas moving | Peak, antennas starting together or blocked |
|---|---:|---:|---:|
| ESP32, receiver, relay, sensors, and everything on 3.3 V | 0.65 A | 0.96 A | 0.96 A |
| Amplifier | 0.30 A | 0.75 A | 0.75 A |
| Two antenna servos | 0.50 A | 0.50 A | 1.60 A |
| **Total** | **1.45 A** | **2.21 A** | **3.31 A** |
| Input needed, TI chip (calculated) | 6.00 V | 6.13 V | 6.32 V |
| Input needed, onsemi chip (calculated) | 6.37 V | 6.62 V | 6.97 V |
| Left over at 6.5 V, onsemi chip | +0.13 V | **-0.12 V** | **-0.47 V** |

- The input needed comes from the typical curves of each maker. A single chip can be worse.
- The last column is over the 3 A rating. A servo draws about its blocked current for a moment each time it starts.
- In that moment the 5 V could sag to about 4.5 V (calculated). The ESP32 board's own regulator needs about that much, so the ESP32 could restart.
- Any sag of the 6.5 V while the legs push comes off as well. It has not been measured.
- Heat in 45 °C air at 1.45 A, calculated: 103 °C with a TI chip, 155 °C with an onsemi chip. The cooling of the module is assumed.
- ESP32, receiver, relay and sensors alone keep 0.28 V to spare at their peak, calculated for the onsemi chip.

So the LM2596 should carry the electronics, but the amplifier and both antennas together are close to its limit. Test your module before the ESP32 goes in and before F2 is fitted:

1. Feed 6.5 V into it and load the 5 V with 1.0, 1.5 and 2.2 A, ten minutes each.
2. Do it again with 6.2 V.
3. It passes if the output stays above 4.9 V and the chip's case below 85 °C.

If it fails, leave F2 out. The robot then runs without sound and antennas.

### Fuse F2

F2 is 3 A. It protects the wires to the amplifier and the antennas, not the LM2596. That branch takes 1.25 A at its peak and 2.35 A with both antennas blocked (estimate), so F2 does not open for a blocked antenna.

A larger fuse could stay whole in a short circuit, because the LM2596 limits its own current. Even 3 A may open late or not at all. How fast it opens has not been tested. Until it does, a short on this branch pulls the whole 5 V down: the ESP32 restarts, the relay opens and the legs go loose.

### USB

- USB and the robot's own supply must never be on together. Espressif allows only one supply at a time.
- On the original ESP32-DevKitC V4 a diode stops the robot's 5 V from flowing back into the computer. Copies may not have it.
- USB feeds the whole 5 V of the robot, and with F2 fitted also the amplifier and the antennas. The board has no fuse for this. **Take F2 out before you connect USB**, or do not play sounds or move the antennas on USB.
- On USB, 5 V also reaches the output of the unpowered LM2596. The data sheet does not cover this case. Check that the module stays cold.

### 3.3 V

Everything on the ESP32 board's own regulator adds up to about 0.45 A, and 0.70 A at the peak (estimate). It must be rated for 0.8 A or more.

## Fit

Checked with module sizes against the body of the [v9 CAD](../../../../cad/README.md).

| Check | Result |
|---|---|
| Overlap between parts, plugs and wire bends | None |
| Parts under a module | None |
| Least room below a plug with 25 mm for plug and bend | 8.7 mm, over the speaker saddle |
| USB plug to the side rail | Passes 5.5 mm below it |
| XT60 face to the rear end plate | 34.8 mm, less the mating plug and the bend of its wires |

These gaps are smaller than the uncertainty in the module sizes, so **print the board 1:1 and lay the real modules on it before you order it**:

| Gap | mm |
|---|---|
| C3 to SZBK07 heatsink | 0.3 |
| Voltage sensor to SZBK07 heatsink | 0.6 |
| Voltage sensor to PWR plug and R8 | 0.3 |
| Current sensor to SZBK07 | 1.0 |

The heatsink width (about 53 mm) was read from a photo of the built robot, not measured. The CAD model shows 45 mm. If C3 touches, leave its legs a little long and lean it away from the heatsink.

## Checks on real hardware

- [ ] Modules on a 1:1 print, then the print in the body with the battery plug, servo plugs and head cables.
- [ ] SZBK07 turned 180 degrees: its trimmers, switch and screws can still be reached, and its terminals match the + and - print.
- [ ] Resistance from SZBK07 IN- to OUT- with power off. The board keeps battery negative and ground apart, as on V1.1B.
- [ ] Before fitting modules: no short from any supply to ground, or from 5V to 5VA while F2 is out.
- [ ] First power from a current-limited supply with the ESP32 and servos unplugged: 6.5 V, then 5.0 V.
- [ ] Load test of the LM2596, as above. Then fit F2 and measure 5VA.
- [ ] LM2596 on USB alone: stays cold.
- [ ] 6.5 V at the LM2596 input while the legs push, with a scope if you have one.
- [ ] 5 V at the ESP32 while the sound plays and both antennas move: never below 4.75 V.
- [ ] ESP32 starts and uploads with each optional plug in use.
- [ ] Battery and current readings against a meter. Check the sign of the current: the sensor is turned compared with V1.1B.
- [ ] Both I2C buses find their devices with the real head cable.
- [ ] Load test in steps to the real servo current. Feel the relay, sensor terminals, PCA9685 terminal and switch.
- [ ] Wi-Fi range. The 5VA wires and two plugs now sit next to the ESP32 antenna.
