"""Build the release firmware images with the same result on every computer.

    python tools/build_release.py <output folder> [environment ...]

Folder names of the build computer are mapped to fixed names, so the images hold
no private paths and do not depend on where the source is. The build stops if
src/live_robot_secrets.h exists: its Wi-Fi password would end up in the image.
"""
import concurrent.futures
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ENVIRONMENTS = ["esp32dev", "esp32dev-face", "esp32dev-depth"]
FLASH_LAYOUT = [("bootloader.bin", 0x1000), ("partitions.bin", 0x8000),
                ("boot_app0.bin", 0xE000), ("firmware.bin", 0x10000)]


def pio(*args, **kwargs):
    return subprocess.run(["pio", *args], cwd=ROOT, text=True, capture_output=True, **kwargs)


def build(name, output, core):
    build_dir = output / ".build" / name
    maps = []
    for folder, alias in ((build_dir, "build"), (ROOT, "domino"), (core, "platformio")):
        maps.append(f"-ffile-prefix-map={folder.as_posix()}={alias}")
        # Windows paths reach the compiler with either slash.
        maps.append("-ffile-prefix-map=" + str(folder).replace("\\", "\\\\") + f"={alias}")
    env = dict(os.environ, PLATFORMIO_BUILD_DIR=str(build_dir),
               PLATFORMIO_BUILD_FLAGS=" ".join(dict.fromkeys(maps)))
    result = pio("run", "-e", name, env=env)
    if result.returncode:
        raise SystemExit(f"{name} failed\n{result.stdout[-3000:]}\n{result.stderr[-3000:]}")
    target = output / name
    target.mkdir(parents=True, exist_ok=True)
    for file in ("bootloader.bin", "partitions.bin", "firmware.bin"):
        shutil.copyfile(build_dir / name / file, target / file)
    shutil.copyfile(core / "packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin",
                    target / "boot_app0.bin")
    # One image for an empty board, written at address 0.
    full = bytearray()
    for file, offset in FLASH_LAYOUT:
        data = (target / file).read_bytes()
        if len(full) > offset:
            raise SystemExit(f"{name}: {file} overlaps the part before it")
        full += b"\xff" * (offset - len(full)) + data
    (target / "full-image.bin").write_bytes(full)
    home = Path.home().name.encode()
    for file in target.glob("*.bin"):
        data = file.read_bytes()
        if home.lower() in data.lower() or re.search(rb"[A-Za-z]:[\\/]+Users[\\/]", data):
            raise SystemExit(f"{name}/{file.name} contains a folder name of this computer")
    return name, {file.name: hashlib.sha256(file.read_bytes()).hexdigest()
                  for file in sorted(target.glob("*.bin"))}


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    if (ROOT / "src/live_robot_secrets.h").exists():
        raise SystemExit("Remove src/live_robot_secrets.h before a release build.")
    output = Path(sys.argv[1]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    names = sys.argv[2:] or ENVIRONMENTS
    core = Path(json.loads(pio("system", "info", "--json-output", check=True).stdout)["core_dir"]["value"])
    # Install first: parallel builds must not install the same package twice.
    pio("pkg", "install", *[arg for name in names for arg in ("-e", name)], check=True)
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
        hashes = dict(pool.map(lambda name: build(name, output, core), names))
    (output / "hashes.json").write_text(json.dumps(hashes, indent=2) + "\n", newline="\n")
    print(json.dumps({name: files["firmware.bin"] for name, files in hashes.items()}, indent=2))


if __name__ == "__main__":
    main()
