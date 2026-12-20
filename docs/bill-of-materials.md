# Bill of materials

Parts for the intended Domino build, with notes where the prototype differs. The electronics are the same family as my earlier
[SpotMicroESP32 Nitro build](https://github.com/Blacksheep909/SpotMicroESP32-Nitro-Fork), whose parts come from
Michael Kubina's [SpotMicroESP32 bill of material](https://github.com/michaelkubina/SpotMicroESP32/#bill-of-material).
Domino's own board, [PCB V1.1B](../hardware/pcb/domino-quadruped-pcb-v1.1b), is a cleaned-up
version of that layout with extra headers.

![Domino PCB V1.1B layout](images/domino-pcb-1.png)

## Electronics

| Qty | Part | What it does on Domino |
| ---: | --- | --- |
| 1 | **ESP32-DevKitC** | Main controller. PlatformIO board `esp32dev`, Arduino framework. |
| 1 | **PCA9685** 16-channel 12-bit PWM driver module | Drives the 12 servos over I2C. Channels 0-4, 7-11, 14 and 15 are used; 5, 6, 12 and 13 are free. Pulses run 500-2500 µs across 270°. |
| 1 | **SZBK07** DC-DC buck converter module (20 A class) | Steps the battery down to the servo rail. |
| 1 | Logic-rail step-down module (`V-REGULATOR` footprint) | 5 V for the ESP32 and the modules, as in the SpotMicro design. |
| 1 | **0-25 V voltage sensor module** | Battery voltage on ESP32 GPIO36 (`SENSOR_VP`). Nominal 5:1 divider, calibrated in `platformio.ini`. |
| 1 | **MPU6050** (GY-521) IMU | Measures body motion and orientation. |
| 1 | **Current sensor module** | Measures battery current. See the build note below before choosing a module. |
| 1 | **KY-019 / HW-482** 5 V relay module | Cuts servo power completely. |
| 1 | **SpeedyBee Nano 2.4 GHz ExpressLRS receiver** (ESP8285) | CRSF link, wired to the ESP32's UART2 RX. |
| 1 | **Boxer** ExpressLRS transmitter | Radio control and the arm/disarm switch. |
| 1 | XT60PW battery connector, buzzer and LED headers | Provided by PCB V1.1B. |

Build notes: The IMU and current sensor are required for the intended build even if omitted from an earlier prototype. The IMU needs the firmware IMU feature enabled. INA226 with an external shunt is supported by the firmware, but the current-sensor module and rating are not yet specified for the prototype power path.

## Actuators

| Qty | Part | Used for |
| ---: | --- | --- |
| 4 | 270° digital metal-gear servo, **DS3240 (40 kg-class)** | Shoulders (hip joint of each leg) |
| 8 | 270° digital metal-gear servo, **DS3230 (30 kg-class)** | Upper and lower leg drives |

## Power

| Qty | Part | Notes |
| ---: | --- | --- |
| 2 | **CNHL 1500 mAh 4S LiPo** | Treated electrically as one 4S pack. A recorded session read 14.5-15.3 V. |

## Mechanics

- Carbon-fibre rods and tubes for the frame rails and leg members.
- 3D-printed white parts: electronics cage, servo mounts, joints and clamps.
- A closed 4-bar linkage on each leg, with a spring across the linkage.
- Rounded dark feet.

### Prototype dimensions and fasteners

The v10 build notes specify 8 mm OD × 6 mm ID carbon tube. Cut four 500 mm body rails, four 150 mm upper-leg tubes, four 150 mm linkage rods and four 200 mm lower-leg tubes.

| Location | Fasteners or hardware |
| --- | --- |
| Leg drives and clamps | M3 × 8 low-head, M3 × 14, M3 × 18, M3 × 20, M3 × 30 and M3 × 40; use the assembly locations, not length alone |
| Face plate | Six M3 × 20 countersunk screws |
| OLED bezel and depth-sensor mount | Six M2.5 × 6 and two M2 × 5 screws, respectively |
| Pivots | Four MR63ZZ bearings (3 × 6 × 2.5 mm) |

The prototype wiring notes specify 14 AWG for the short converter input leads. This is not a wire-sizing recommendation for the entire harness.

The full CAD (STEP, URDF and USD) is in the repository; see the [CAD design notes](cad-design.md).

## Servo channels

| Leg | Hip | Upper | Lower |
| --- | ---: | ---: | ---: |
| Front-left (FL) | 0 | 1 | 2 |
| Front-right (FR) | 3 | 4 | 15 |
| Back-left (BL) | 14 | 7 | 8 |
| Back-right (BR) | 9 | 10 | 11 |

## Still to verify before a hardware build

- Final current-sensor module and rating, main switch and supply protection, fuse rating, and verified wire sizing for the complete harness.
- Actual screen and depth-sensor board fit, and measured assembled mass. Simulation mass is not a scale measurement.
- Record the fitted variants and actual measurements in the [as-built record](build-record-template.md).

**Do not connect a battery to the prototype PCB until the servo-power path and protection are verified.**
