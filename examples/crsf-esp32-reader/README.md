# ESP32 CRSF Reader Example

This PlatformIO example reads CRSF / ExpressLRS RC channel frames on an ESP32 without running the full Domino robot firmware.

Use it when bringing up a receiver or checking channel mappings before connecting servos.

## Hardware

- ESP32 DevKit.
- CRSF / ExpressLRS receiver.
- Receiver TX wired to ESP32 RX pin 16.
- Common ground between receiver and ESP32.

The example initializes `Serial2` at 420000 baud and prints decoded channel values to the USB serial monitor at 115200 baud.

## What the reader checks

Leave the servos disconnected. Power the receiver at the voltage specified for its board, link it to the transmitter, and move one stick or switch at a time in the serial monitor. Check that only the expected channels move before trying the full [Domino bring-up](../../docs/live-hardware-bring-up.md).

Packed RC channels are frame type 0x16. Its 22-byte payload stores sixteen 11-bit channel values. The example checks the address and length, validates CRC-8/DVB-S2 (polynomial 0xD5), then unpacks the channels and scales them to the usual 1000-2000 microsecond range. The [robot parser](../../src/crsf.cpp) adds link-health tracking for the control loop; this example does not drive servos or validate a hardware failsafe.

## Build

```powershell
pio run
```

## Monitor

```powershell
pio device monitor
```

The reusable standalone version is published here:

- [Blacksheep909/ESP32_CRSF_Reader](https://github.com/Blacksheep909/ESP32_CRSF_Reader)
