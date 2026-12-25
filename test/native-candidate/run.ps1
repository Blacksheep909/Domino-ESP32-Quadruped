$ErrorActionPreference = "Stop"

# Host checks for the PCB V1.2B firmware: pure logic, pin guards, and the firmware
# simulator with the relay and the head IMU mount switched on.
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$sil = Join-Path $repoRoot "simulation\sil"
$compiler = Join-Path $env:USERPROFILE ".platformio\packages\toolchain-gccmingw32\bin\g++.exe"
if (-not (Test-Path -LiteralPath $compiler)) {
    throw "Native compiler not found. Install it with: pio pkg install --global --tool platformio/toolchain-gccmingw32"
}
$env:PATH = "$(Split-Path -Parent $compiler);$env:PATH"
$output = Join-Path $sil "bin"
New-Item -ItemType Directory -Force -Path $output | Out-Null
$flags = @("-std=c++11", "-Wall", "-Wextra", "-Wno-unused-variable", "-I$repoRoot\src")

$test = Join-Path $output "domino_candidate_test.exe"
& $compiler @flags -O1 -static -DDOMINO_IMU_MOUNT_HEAD=1 `
    (Join-Path $PSScriptRoot "candidate_test.cpp") (Join-Path $repoRoot "src\power_monitor_math.cpp") -o $test
if ($LASTEXITCODE -ne 0) { throw "Candidate tests failed to compile" }
& $test
if ($LASTEXITCODE -ne 0) { throw "Candidate tests failed" }

# VL53L5CX: ST's driver, the bus layer and src/depth_driver.cpp against a
# simulated sensor.
$uld = Join-Path $repoRoot "lib_optional\VL53L5CX_ULD\src"
$depth = Join-Path $output "domino_depth_test.exe"
& $compiler @flags -O1 -static -DDOMINO_DEPTH_ENABLED=1 "-I$uld" `
    (Join-Path $PSScriptRoot "depth_test.cpp") (Join-Path $repoRoot "src\depth_driver.cpp") `
    (Join-Path $uld "platform.cpp") (Join-Path $uld "vl53l5cx_api.cpp") -o $depth
if ($LASTEXITCODE -ne 0) { throw "Depth sensor tests failed to compile" }
& $depth
if ($LASTEXITCODE -ne 0) { throw "Depth sensor tests failed" }

# Every one of these pin choices must be refused by the compiler.
$pins = Join-Path $repoRoot "src\board_pins.h"
$bad = @("DOMINO_AUDIO_DIN_PIN=27", "DOMINO_AUDIO_BCLK_PIN=27", "DOMINO_AUDIO_LRC_PIN=27",
    "DOMINO_STATUS_LED_PIN=27", "DOMINO_STATUS_LED_PIN=36", "DOMINO_DEPTH_INT_PIN=23",
    "DOMINO_DEPTH_LPN_PIN=32", "DOMINO_CURRENT_ADC_PIN=36", "DOMINO_VOLTAGE_ADC_PIN=4",
    "DOMINO_IMU_POWER_PIN=2")
$ErrorActionPreference = "Continue"
& $compiler @flags -fsyntax-only -x c++ $pins 2>$null
if ($LASTEXITCODE -ne 0) { throw "board_pins.h does not compile with the default pins" }
foreach ($define in $bad) {
    & $compiler @flags -fsyntax-only -x c++ "-D$define" $pins 2>$null
    if ($LASTEXITCODE -eq 0) { throw "Pin conflict accepted: $define" }
}
$ErrorActionPreference = "Stop"
Write-Host "pin guards: PASS ($($bad.Count) conflicts refused)"

& (Join-Path $sil "build.ps1") -OutputName "domino_sil_candidate.exe" `
    -Defines @("DOMINO_SERVO_RELAY_ENABLED=1", "DOMINO_IMU_MOUNT_HEAD=1")
& (Join-Path $output "domino_sil_candidate.exe") | Select-Object -Last 1
if ($LASTEXITCODE -ne 0) { throw "Simulator scenario failed with the relay enabled" }
