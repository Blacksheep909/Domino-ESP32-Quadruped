# Domino sound presets

Edit [droid_presets.json](droid_presets.json), then run this from the repository root:

    node sounds/build.mjs

This regenerates the WAV files, [the listening page](preview.html), and [the firmware preset table](../src/droid_voice_presets.h).

For prototype wiring and what has not been verified on hardware, see the [face and audio notes](../docs/face-voice-firmware-steps.md).
