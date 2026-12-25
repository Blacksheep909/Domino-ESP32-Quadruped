# Connector map, V1.2B layout 2

> **UNBUILT PROTOTYPE**, not supported or qualified. [Firmware 0.8.31 and earlier does not match this pin map](../README.md#firmware-0831-and-earlier-does-not-run-this-board).

Pin 1 is the square pad. Positions are millimetres from the top left corner, parts side, USB edge at the top.
"5V" is the LM2596 output. "5V_ACC" is the separate accessory supply. Every ESP32 signal pin takes **3.3 V at most**.

**Check every cable before you plug it in.** Every I2C plug here is 3V3, GND, SDA, SCL. A display cable made for an older Domino board can have another order and put power on the signal pins, so re-pin it first.

## Expansion plugs: what is optional

You can leave any of these empty. Firmware 0.8.31 can already drive EYE 1 and EYE 2, but only when it is built with `DOMINO_FACE_ENABLED=1`. It does not use FEET or SPARE IO. None of these plugs has been tried on this board.

| Plug | Use | Rules |
|---|---|---|
| FEET | Four foot switches between 3V3 and F1 to F4 | F1 and F3 share pins with SONAR B, F2 with BUZZER, F4 with SONAR A. Fit one or the other. F1 and F2 need the ESP32's internal pull-down switched on; F3 and F4 have a 2k pull-down on the board. F3 and F4 can also read an analogue sensor up to 3.3 V if R5 and R7 are left out |
| AUX I2C | Extra 3.3 V I2C device | Same bus as the servo driver: a stuck device can stop the servos. Addresses 0x40 and 0x70 are taken by the PCA9685 |
| SPARE IO | GPIO5 and GPIO15 | Both are read by the ESP32 at power-up. Nothing connected may pull them low then |
| EYE 2 | Second display | Same bus as EYE 1, so it needs a different address. The firmware expects 0x3C for the left eye and 0x3D for the right eye |
| PWR | 5 V and 3.3 V for small sensors | 0.2 A in total. Not for servos, lights or an amplifier |

Not brought out on purpose: GPIO0 and GPIO12 (they can stop the ESP32 from starting), GPIO1 (USB), GPIO6 to 11 (flash memory). PCA9685 channels 14 and 15 are free on the module itself.

## Sonar

SONAR A was U4 on V1.1B, SONAR B was U3. A 5 V sonar sent 5 V into the ESP32 on V1.1B. R4 to R7 now bring that down to 3.3 V.

## CN1 XT60PW-M

Battery inlet, plug from the rear. Pin 1 at 17.9, 39.6.

| Pin | Label | Net |
|---|---|---|
| 1 | + | BAT_IN |
| 2 | - | BAT_NEG |

## SW1 Power switch wires

The KiCad files call this part "Main switch wires".

Solder pads for the panel switch wires: 14 AWG on C and NO, thin wire on the LED. Pin 1 at 5.2, 28.6.

| Pin | Label | Net |
|---|---|---|
| 1 | C | BAT_IN |
| 2 | NO | BAT_SWITCHED |
| 3 | LED+ | LED_GPIO2 |
| 4 | LED- | GND |

## U9 ACS712-30A module

Current sensor module, 30 A type. Pin 1 at 21.1, 5.3.

| Pin | Label | Net |
|---|---|---|
| 1 | IN+ | BAT_SENSED |
| 2 | IN- | BAT_SWITCHED |
| 3 | VCC | 5V |
| 4 | S | IBAT_RAW |
| 5 | GND | GND |

## U7 0-25V sensor module

Voltage divider module 30k / 7.5k. Pin 1 at 68.1, 57.9.

| Pin | Label | Net |
|---|---|---|
| 1 | VIN | BAT_SENSED |
| 2 | GND(in) | GND |
| 3 | S | VBAT_ADC_GPIO36 |
| 4 | VCC | 5V |
| 5 | GND | GND |

## U11 SZBK07 converter

Step-down converter set to 6.5 V, turned 180 degrees on its four original holes. Pin 1 at 81.1, 19.7.

| Pin | Label | Net |
|---|---|---|
| 1 | BAT+ | BAT_SENSED |
| 2 | BAT- | BAT_NEG |
| 3 | OUT+ | 6V5 |
| 4 | OUT- | GND |

## LM1 LM2596 module 5.0V

Step-down module fed from 6.5 V, set to 5.0 V. Pin 1 at 91.4, 42.4.

| Pin | Label | Net |
|---|---|---|
| 1 | IN+ | 6V5 |
| 2 | IN- | GND |
| 3 | OUT+ | 5V |
| 4 | OUT- | GND |

## U5 KY-019 relay module

5 V relay module, 10 A contact. Pin 1 at 20.6, 85.4.

| Pin | Label | Net |
|---|---|---|
| 1 | IN | RELAY_GPIO27 |
| 2 | VCC | 5V |
| 3 | GND | GND |
| 4 | COM | 6V5 |
| 5 | NO | 6V5_SERVO |
| 6 | NC | not connected |

## J5 PCA9685 POWER

14 AWG wires to the PCA9685 screw terminal. Pin 1 at 57.5, 56.7.

| Pin | Label | Net |
|---|---|---|
| 1 | - | GND |
| 2 | + | 6V5_SERVO |

## C3 1500uF 16V

Servo rail capacitor, low ESR, standing. Pin 1 at 45.0, 59.2.

| Pin | Label | Net |
|---|---|---|
| 1 | + | 6V5_SERVO |
| 2 | - | GND |

## U2 ESP32-DevKitC-32E

Main controller, in sockets. Pin 1 at 139.2, 53.1.

| Pin | Label | Net |
|---|---|---|
| 1 | 3.3V | 3V3 |
| 2 | EN | not connected |
| 3 | GPIO36 | VBAT_ADC_GPIO36 |
| 4 | GPIO39 | IBAT_ADC_GPIO39 |
| 5 | GPIO34 | FOOT3_GPIO34 |
| 6 | GPIO35 | FOOT4_GPIO35 |
| 7 | GPIO32 | HEAD_SDA_GPIO32 |
| 8 | GPIO33 | HEAD_SCL_GPIO33 |
| 9 | GPIO25 | AMP_LRC_GPIO25 |
| 10 | GPIO26 | AMP_BCLK_GPIO26 |
| 11 | GPIO27 | RELAY_GPIO27 |
| 12 | GPIO14 | TRIGA_GPIO14 |
| 13 | GPIO12 | not connected |
| 14 | GND | GND |
| 15 | GPIO13 | TRIGB_FOOT1_GPIO13 |
| 16 | GPIO9 | not connected |
| 17 | GPIO10 | not connected |
| 18 | GPIO11 | not connected |
| 19 | 5V | 5V |
| 20 | GND | GND |
| 21 | GPIO23 | AMP_DIN_GPIO23 |
| 22 | GPIO22 | SCL_GPIO22 |
| 23 | GPIO1 | not connected |
| 24 | GPIO3 | IBUS_GPIO3 |
| 25 | GPIO21 | SDA_GPIO21 |
| 26 | GND | GND |
| 27 | GPIO19 | TOF_INT_GPIO19 |
| 28 | GPIO18 | TOF_LPN_GPIO18 |
| 29 | GPIO5 | IO5 |
| 30 | GPIO17 | CRSF_RX_GPIO17 |
| 31 | GPIO16 | CRSF_TX_GPIO16 |
| 32 | GPIO4 | BUZZER_FOOT2_GPIO4 |
| 33 | GPIO0 | not connected |
| 34 | GPIO2 | LED_GPIO2 |
| 35 | GPIO15 | IO15 |
| 36 | GPIO8 | not connected |
| 37 | GPIO7 | not connected |
| 38 | GPIO6 | not connected |

## U10 PCA9685 board

16-channel servo driver, in sockets. Pin 1 at 38.2, 71.0.

| Pin | Label | Net |
|---|---|---|
| 1 | GND | GND |
| 2 | OE | not connected |
| 3 | SCL | SCL_GPIO22 |
| 4 | SDA | SDA_GPIO21 |
| 5 | VCC | 3V3 |
| 6 | V+ | not connected |
| 7 | GND | GND |
| 8 | OE | not connected |
| 9 | SCL | SCL_GPIO22 |
| 10 | SDA | SDA_GPIO21 |
| 11 | VCC | 3V3 |
| 12 | V+ | not connected |
| 13 | 0 | not connected |
| 14 | 1 | not connected |
| 15 | 2 | not connected |
| 16 | 3 | not connected |
| 17 | 4 | not connected |
| 18 | 5 | not connected |
| 19 | 6 | not connected |
| 20 | 7 | not connected |
| 21 | 8 | not connected |
| 22 | 9 | not connected |
| 23 | 10 | not connected |
| 24 | 11 | not connected |
| 25 | 12 | not connected |
| 26 | 13 | not connected |
| 27 | 14 | not connected |
| 28 | 15 | not connected |

## J1 CRSF

Radio receiver, V1.1B pin order. Pin 1 at 101.0, 86.8.

| Pin | Label | Net |
|---|---|---|
| 1 | GND | GND |
| 2 | 5V | 5V |
| 3 | RX | CRSF_RX_GPIO17 |
| 4 | TX | CRSF_TX_GPIO16 |

## J2 IBUS

V1.1B pin order. GPIO3 is shared with USB: unplug it to upload firmware. Pin 1 at 111.9, 86.8.

| Pin | Label | Net |
|---|---|---|
| 1 | GND | GND |
| 2 | 5V | 5V |
| 3 | S | IBUS_GPIO3 |

## J3 BUZZER

V1.1B pin order. Shares GPIO4 with FEET pin F2. Pin 1 at 120.3, 86.8.

| Pin | Label | Net |
|---|---|---|
| 1 | GND | GND |
| 2 | 3V3 | 3V3 |
| 3 | S | BUZZER_FOOT2_GPIO4 |

## U4 SONAR A

V1.1B pin order. ECHO now divided to 3.3 V for GPIO35. Pin 1 at 101.0, 79.6.

| Pin | Label | Net |
|---|---|---|
| 1 | 5V | 5V |
| 2 | TRG | TRIGA_GPIO14 |
| 3 | ECH | ECHOA_5V |
| 4 | GND | GND |

## U3 SONAR B

V1.1B pin order. ECHO now divided to 3.3 V for GPIO34. Pin 1 at 112.0, 79.6.

| Pin | Label | Net |
|---|---|---|
| 1 | 5V | 5V |
| 2 | TRG | TRIGB_FOOT1_GPIO13 |
| 3 | ECH | ECHOB_5V |
| 4 | GND | GND |

## J4 EYE 1

OLED eye on the head I2C bus (V1.1B OLED plug). Pin 1 at 101.0, 72.4.

| Pin | Label | Net |
|---|---|---|
| 1 | 3V3 | 3V3 |
| 2 | GND | GND |
| 3 | SDA | HEAD_SDA_GPIO32 |
| 4 | SCL | HEAD_SCL_GPIO33 |

## J7 GYRO

Head-mounted MPU6050 on the head I2C bus. Only gyro connection on the board. Pin 1 at 142.1, 57.6.

| Pin | Label | Net |
|---|---|---|
| 1 | 3V3 | 3V3 |
| 2 | GND | GND |
| 3 | SDA | HEAD_SDA_GPIO32 |
| 4 | SCL | HEAD_SCL_GPIO33 |

## J6 DEPTH

VL53L5CX depth sensor on the head I2C bus. Pin 1 at 142.1, 68.1.

| Pin | Label | Net |
|---|---|---|
| 1 | 3V3 | 3V3 |
| 2 | GND | GND |
| 3 | SDA | HEAD_SDA_GPIO32 |
| 4 | SCL | HEAD_SCL_GPIO33 |
| 5 | INT | TOF_INT_GPIO19 |
| 6 | LPn | TOF_LPN_GPIO18 |

## J11 EYE 2

Second OLED eye, same bus as EYE 1. Pin 1 at 112.4, 72.4.

| Pin | Label | Net |
|---|---|---|
| 1 | 3V3 | 3V3 |
| 2 | GND | GND |
| 3 | SDA | HEAD_SDA_GPIO32 |
| 4 | SCL | HEAD_SCL_GPIO33 |

## J12 AUX I2C

OPTIONAL. Spare 3.3 V I2C on the servo bus. A fault here can stop the servos. Pin 1 at 123.8, 72.4.

| Pin | Label | Net |
|---|---|---|
| 1 | 3V3 | 3V3 |
| 2 | GND | GND |
| 3 | SDA | SDA_GPIO21 |
| 4 | SCL | SCL_GPIO22 |

## J8 AMP

MAX98357A amplifier. Pin 1 at 101.0, 65.2.

| Pin | Label | Net |
|---|---|---|
| 1 | LRC | AMP_LRC_GPIO25 |
| 2 | BCK | AMP_BCLK_GPIO26 |
| 3 | DIN | AMP_DIN_GPIO23 |
| 4 | GND | GND |
| 5 | 5VA | 5V_ACC |

## J9 ANTENNAS

Antenna servo power only. Signals stay on PCA9685 channels 12 and 13. Pin 1 at 114.4, 65.2.

| Pin | Label | Net |
|---|---|---|
| 1 | 5VA | 5V_ACC |
| 2 | GND | GND |
| 3 | GND | GND |
| 4 | 5VA | 5V_ACC |

## J10 5VA IN

From the separate accessory 5 V regulator. Pin 1 at 126.0, 65.2.

| Pin | Label | Net |
|---|---|---|
| 1 | + | 5V_ACC |
| 2 | - | GND |

## J13 FEET

OPTIONAL. Four foot switches that close to 3.3 V. Shares pins with SONAR and BUZZER. Pin 1 at 123.0, 79.6.

| Pin | Label | Net |
|---|---|---|
| 1 | 3V3 | 3V3 |
| 2 | F1 | FOOT1_IN |
| 3 | F2 | FOOT2_IN |
| 4 | F3 | FOOT3_GPIO34 |
| 5 | F4 | FOOT4_GPIO35 |
| 6 | GND | GND |

## J14 SPARE IO

OPTIONAL. The two free ESP32 pins. 3.3 V only, must not be pulled low at power-up. Pin 1 at 128.7, 86.8.

| Pin | Label | Net |
|---|---|---|
| 1 | 3V3 | 3V3 |
| 2 | IO5 | IO5 |
| 3 | I15 | IO15 |
| 4 | GND | GND |

## J15 PWR

OPTIONAL. Regulated power for small sensors, 0.2 A in total. Pin 1 at 78.2, 62.2.

| Pin | Label | Net |
|---|---|---|
| 1 | 5V | 5V |
| 2 | GND | GND |
| 3 | 3V3 | 3V3 |
| 4 | GND | GND |
