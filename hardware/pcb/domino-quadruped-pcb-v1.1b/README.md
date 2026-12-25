# Domino Quadruped PCB V1.1B

This folder contains the Gerber manufacturing packages for the Domino Quadruped PCB V1.1B, the board used in the [build guide](../../../docs/build-guide.md).

> Work in progress: this is a prototype hardware package. Inspect the Gerbers and confirm the connector pinout, power path, and mounting requirements before ordering or assembling the board.

## Files

| Path | Purpose |
| --- | --- |
| [`gerbers/Gerber_Domino_Quadruped_PC_V1.1B_2026-06-13.zip`](gerbers/Gerber_Domino_Quadruped_PC_V1.1B_2026-06-13.zip) | Original Gerber/drill package for PCB manufacturing. |
| [`gerbers/Gerber_Domino_Quadruped_PC_V1.1B_2026-12-24_FRTR-silkscreen.zip`](gerbers/Gerber_Domino_Quadruped_PC_V1.1B_2026-12-24_FRTR-silkscreen.zip) | The same board with a small FRTR.lab mark on the top and bottom silkscreen. |

Copper, solder mask, outline and drill files are byte-for-byte the same in both packages. Only the two silkscreen files differ. The marked package has not been ordered, built or tested.

Each package contains copper layers, solder mask, silkscreen, board outline, drill files, a document layer, flying probe data, and a short ordering note.

## Design Context

This board builds on the SpotMicro ESP32 Nitro quadruped PCB concept: an ESP32-based controller board that consolidates servo control, receiver wiring, sensor connections, and power/control headers.

Domino V1.1B moves that idea toward a cleaner robot-specific board:

- Extra headers for expansion, bring-up, and receiver wiring.
- Continued ESP32/PCA9685 control architecture.
- SpotMicro-style 0-25 V battery divider routed to ESP32 GPIO36 (`SENSOR_VP`).
- Separate analog current-sensor footprint routed to GPIO39 (`SENSOR_VN`).
- Cleaner connector placement and silkscreen presentation.
- Better fit for the Domino electronics cage.
- Fixes for practical issues found while testing with the older board.

![Domino PCB V1.1B layout view](../../../docs/images/domino-pcb-1.png)

![Domino PCB V1.1B render](../../../docs/images/domino-pcb-2.png)

## Bring-Up Notes

> **Servo relay:** on this board the servo supply runs through the relay contact, and ESP32 GPIO27 switches the relay. Firmware 0.8.31 and earlier never switches GPIO27 on, so with a relay module fitted as marked the servos get no power. The optional sound setting in that firmware uses GPIO27 for sound data, which would switch servo power on and off. **Do not turn on `DOMINO_AUDIO_ENABLED` on this board** unless `DOMINO_AUDIO_DIN_PIN` is set to another free pin.

> **Battery voltage:** the 0-25 V module divides by 5. A full 4S battery (16.8 V) then puts 3.36 V on GPIO36, which is more than the 3.3 V limit of the pin. A 10 kOhm resistor between S and GND of the module makes it 8:1, or 2.1 V. `DOMINO_VOLTAGE_DIVIDER_RATIO_MILLI` must match: 5000 without the resistor, 8000 with it. These values are calculated. Check them with a meter.

> **Sonar plugs:** ECHO goes straight to GPIO34 and GPIO35. Do not connect a sonar with a 5 V ECHO signal. The ESP32 pins take 3.3 V at most.

Before installing the PCB in the robot:

1. Inspect the Gerbers in a PCB viewer.
2. Confirm board outline and mounting holes against the electronics cage.
3. Confirm receiver power, ground, and CRSF signal routing.
4. Power logic and servo rails carefully.
5. Compare the GPIO36 voltage reading against a trusted multimeter.
6. Test one servo channel before connecting all twelve servos.

See [../../../docs/electronics.md](../../../docs/electronics.md) for broader electronics notes.
