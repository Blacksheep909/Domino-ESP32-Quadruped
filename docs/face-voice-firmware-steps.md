# Face and audio firmware reference

The head includes SSD1309 OLED eyes, MG90S antennas, MAX98357A audio, and an optional VL53L5CX depth sensor. See [DQ-03 (PDF)](guides/pdf/Domino-DQ-03-Electronics-and-Wiring-PCB-V1.2B.pdf) for wiring and [DQ-04 (PDF)](guides/pdf/Domino-DQ-04-Software-and-Operation-Studio-0.5.10.pdf) for firmware selection.

| Build | Features |
| --- | --- |
| `esp32dev` | Standard PCB V1.2B build, including audio. |
| `esp32dev-face` | Adds OLED eyes and antenna servos. |
| `esp32dev-depth` | Enables optional depth readings for testing. |

## Source reference

- **Audio:** `src/droid_voice.*` plays I2S emotes from `src/droid_voice_presets.h`. The LIVE voice command accepts play/volume actions; capability `droidVoice`. `src/droid_reactions.*` handles IMU-triggered reactions.
- **OLED:** `src/face_renderer.*`, `src/face_engine.*` and `src/face.*` implement eye animations, battery and telemetry views, with settings stored in NVS `face`. The screens share the head I2C bus (`Wire1`, GPIO32 SDA, GPIO33 SCL) at addresses 0x3C and 0x3D. Use `DOMINO_FACE_LEFT_FLIP` and `DOMINO_FACE_RIGHT_FLIP` for orientation. Studio's LIVE / SCREENS page controls the displays.
- **Antennas:** `DOMINO_ANTENNAS_ENABLED=1` activates PCA9685 channels 12 and 13.
- **Personality:** `src/personality.*` controls curious, happy, bow, look and shy emotes. Studio's LIVE / EMOTES page manages settings and previews; NVS record `personality` is separate from calibration.
- **Depth sensor:** `DOMINO_DEPTH_ENABLED=1` enables nearest-distance telemetry. It is not used for locomotion control.

The optional head functions have software tests in the SIL and Studio suites; use the guide's first-use checks on the assembled robot.

## Audio wiring and sound presets

MAX98357A: BCLK GPIO26, LRC GPIO25, DIN GPIO23, VIN 5 V and common GND. Use the speaker terminals; GPIO27 is reserved for the servo relay. Volume is controlled through `droidVoiceSetVolume()`; the GAIN pin sets the hardware ceiling. Override audio pins with `DOMINO_AUDIO_*_PIN` flags if appropriate for a custom board.

See the [sound preset build instructions](../sounds/README.md).
