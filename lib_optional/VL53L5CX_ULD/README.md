# ST VL53L5CX driver

`vl53l5cx_api.cpp`, `vl53l5cx_api.h` and `vl53l5cx_buffers.h` are ST's Ultra Lite Driver 1.3.9, unchanged, as shipped in Adafruit VL53L5CX 1.0.1. The licence is in [LICENSE](LICENSE).

`platform.h` and `platform.cpp` are Domino's own bus layer. They send at most 64 bytes at a time so that the motion sensor gets its turn, and they give up instead of waiting for ever.

Domino does not call `vl53l5cx_get_ranging_data()`. It copies as many bytes as the sensor's header says, without a limit. `src/depth_frame.h` reads the frame with limits.

This folder is only built by `pio run -e esp32dev-depth`.
