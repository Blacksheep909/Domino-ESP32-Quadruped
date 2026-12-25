# Electronics Notes

Domino's electronics are built around a practical goal: reduce wiring uncertainty in a twelve-servo robot while keeping the control hardware accessible for testing, repair, and iteration.

> Work in progress: this document describes the current electronics architecture and PCB package. It is not yet a full wiring diagram or production assembly guide.

## System Blocks

The current architecture includes:

- ESP32 DevKit controller.
- PCA9685 16-channel PWM servo driver.
- CRSF/ExpressLRS receiver input.
- External high-current servo power path.
- Regulated logic power.
- MPU6050 IMU.
- Servo harnessing for twelve 270-degree servos.
- Utility headers for sensors, receiver wiring, and bring-up experiments.

## Evolution From SpotMicro Nitro

The first Domino prototype reused the PCB direction from my earlier SpotMicro ESP32 Nitro build. That board collected the ESP32, PCA9685, power distribution, receiver wiring, and sensor/utility connections into one serviceable layout.

For the initial Domino prototype, the CRSF/ExpressLRS receiver change was a wiring-level modification rather than a full PCB redesign. The receiver needed appropriate power, common ground, and its TX signal routed to the ESP32 serial RX input used by the firmware.

That approach let the robot validate the CRSF firmware and mechanical packaging before committing to a new PCB revision.

## Electronics Cage

Domino uses a central electronics cage rather than a sealed body shell. The cage is a functional mechanical feature, not decoration.

Design intent:

- Keep the PCB visible and serviceable.
- Protect the electronics inside the body rails.
- Provide predictable cable routing for twelve servo leads.
- Keep receiver and ESP32 access practical during testing.
- Prevent the body from becoming wider than the leg motion envelope.

![Domino electronics cage](images/domino-electronics-cage.jpg)

This packaging choice matters because quadrupeds become wiring projects very quickly. A central cage makes failures easier to inspect and makes the robot's design decisions visible in photos and reviews.

## Power And Servo Control

The ESP32 controls behavior and state. The PCA9685 generates servo PWM. Servo power must be supplied separately from the ESP32 USB/logic power path.

Bring-up checks:

- ESP32, receiver, PCA9685, and servo power must share ground.
- Servo voltage must match the selected servos.
- The regulator/BEC must handle realistic servo current, including stall events.
- One servo channel should be tested before all twelve servos are connected.
- Mechanical horn alignment should be corrected physically before relying on software trims.

### Measured voltage and current-sensor support

Domino PCB V1.2B carries a common 0-25 V divider module. Its signal goes to ESP32
`SENSOR_VP` / GPIO36; its input is connected to switched battery positive and
ground. The firmware samples this ADC at 10 Hz, averages 16 calibrated
millivolt readings, applies an 8:1 divider, and publishes
measured battery voltage to LIVE by default.

Domino runs on one 4S pack. LIVE derives an
**average** cell voltage by dividing the measured pack voltage by four. It also
shows an estimated LiPo charge percentage from a conservative voltage curve.
Neither value is individual-cell telemetry: voltage sag under servo load,
temperature, pack age, and cell imbalance affect the estimate. Inspecting each
cell independently requires a balance-tap monitor or battery-management IC.

The inexpensive divider and ESP32 ADC both have tolerance. Compare LIVE with a
trusted multimeter under battery power, then adjust
`DOMINO_VOLTAGE_CALIBRATION_PPM` in `platformio.ini` if required. A value of
`1000000` is 1.000000x. The bare 5:1 module puts 3.36 V on the pin at 16.8 V, above
the ESP32 limit. Resistor R3 on PCB V1.2B, 10 kOhm from the
signal to ground, makes it 8:1 (2.10 V at 16.8 V). The default build expects it.

PCB V1.2B measures the battery current with an ACS712 module, 30 A type. R1 and R2
bring its signal down for GPIO39 (28.286 mV per ampere, 1071 mV at zero). The sensor
is coarse, and its zero must be checked on the real board.

The firmware also supports an INA226, which PCB V1.2B does not carry. That interface
supports a
high-side monitor and external shunt, not a selected module for this power path. It
supports the 4S bus-voltage range, while the shunt, PCB copper, connectors, and
monitor module must all be selected for the robot's real peak and stall current.
Register scaling and the SIL reference case follow the
[Texas Instruments INA226 datasheet](https://www.ti.com/lit/ds/symlink/ina226.pdf).

Enable the commented `DOMINO_POWER_*` flags in `platformio.ini` only after:

- Confirming the device is an INA226 at the configured I2C address.
- Measuring the actual shunt resistance and entering it in micro-ohms.
- Choosing a maximum-current scale that covers the protected electrical path.
- Comparing voltage and current against independent bench instruments.
- Verifying shunt dissipation, creepage, wiring, fuse, and connector ratings.

Firmware 0.8.2 also uses the measured divider voltage with the configured
critical and recovery thresholds for its
latched armed-state power fault. The defaults are 12.8 V sustained for 750 ms
and 13.6 V to recover. Treat these as placeholders until the actual 4S pack,
load sag, wiring loss, and desired cell minimum have been measured. The recovery
threshold must remain higher than the critical threshold to provide hysteresis.

The endpoint publishes each field independently: the built-in divider can
populate voltage while current and watts honestly remain unavailable.

### The two converters

| Supply | Made by | Feeds |
| --- | --- | --- |
| 6.5 V | SZBK07, from the battery | Leg servos through the relay, and the 5 V regulator |
| 5 V | LM2596 module, from the 6.5 V | ESP32, receiver, relay, power sensors, and through fuse F2 the amplifier and antennas |
| 3.3 V | Regulator on the ESP32 board | Motion sensor, screens, depth sensor, logic of the servo driver |

There is no third converter. The 5VA IN pads are not joined to the 5 V of the board, so the
amplifier and antennas get their own fuse. The LM2596 must pass a load test first: its data
sheet promises 5 V only from 7 V in, and here it gets 6.5 V. The figures are in the
[board limits](../hardware/pcb/domino-quadruped-pcb-v1.2b/docs/qualification-limits.md). They are
calculated or from data sheets. Nothing has been measured yet.

### Servo power relay

On PCB V1.2B, GPIO27 is wired to the input of the KY-019 relay that carries the
6.5 V servo supply. Nothing else may use that pin; the amplifier's DIN is on
GPIO23. The relay stays open at boot. It closes only when switch SA goes from low
to high with a live radio link and the robot stowed, or while Studio holds a
drive or calibration session. Builds with the relay control switched off are
refused, because the legs would have no power.

## Domino PCB V1.2B

![Domino PCB V1.2B](images/domino-pcb-v1.2b.jpg)

The [board package](../hardware/pcb/domino-quadruped-pcb-v1.2b) has the KiCad project, the Gerber files, the parts list, the connector map and the board limits. [DQ-03](guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf) shows how to build and wire it.

The board has plugs for the head, sound and antennas, and places for the parts that used to be soldered in by hand. The board is design-checked, not yet bench-tested. [DQ-05](guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf) has the first-use checks.

The previous board, V1.1B, is in the [archive](../hardware/pcb/archive/domino-quadruped-pcb-v1.1b).
