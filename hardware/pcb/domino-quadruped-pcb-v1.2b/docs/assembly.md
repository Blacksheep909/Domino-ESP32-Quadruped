# Assembly in short

[DQ-03](../../../../docs/guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf) has every step with drawings. Read the [limits and open checks](qualification-limits.md) first.

1. R1 to R9, C1, C2. All sit in the open.
2. ESP32 and PCA9685 sockets, then the pin headers. Fit PWR before the voltage sensor.
3. C3, standing, long leg in the square **+** pad. R8 goes in first.
4. SZBK07 **turned 180 degrees**: battery input on the right, 6.5 V output on the left. Follow the + and - print. Set it to 6.5 V.
5. LM2596 with its output end at the USB edge. Set it to 5.0 V and load-test it before the ESP32 goes in.
6. XT60, current sensor, voltage sensor and relay.
7. Wires: power switch to C and NO (14 AWG) and LED + and -. Two 14 AWG wires from SERVO - and + to the PCA9685 terminal.
8. LM2596 OUT + through the holder of fuse F2 to 5VA IN +, and OUT - to 5VA IN - (18 AWG). Leave the fuse out until the load test has passed.

Large power pads join the copper directly. Use a strong iron with a wide tip.

**Moving modules over from a V1.1B robot? Leave out its loose parts:** the 10k on the battery reading, the 6.8k / 5.1k / 100 nF on the current reading, and the hand-wired 1500 uF. Any of them left in place makes a reading wrong. Leave out its second 5 V regulator too.

**Check the OLED cable.** The order here is 3V3, GND, SDA, SCL. See the [connector map](connector-map.md).

If a foot sensor plug is fitted, leave SONAR and BUZZER empty.
