# Bill of materials

Parts for the intended Domino build, with notes where the prototype differs. The electronics are the same family as my earlier
[SpotMicroESP32 Nitro build](https://github.com/Blacksheep909/SpotMicroESP32-Nitro-Fork), whose parts come from
Michael Kubina's [SpotMicroESP32 bill of material](https://github.com/michaelkubina/SpotMicroESP32/#bill-of-material).
Domino has its own board, [PCB V1.2B](../hardware/pcb/domino-quadruped-pcb-v1.2b).

This page is an overview. The complete list, with every resistor, plug and screw, is [DQ-01](guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf). What to search for and rough prices are in the [shopping list](guides/Domino-Shopping-List-PCB-V1.2B.csv).

![Domino PCB V1.2B](images/domino-pcb-v1.2b.jpg)

Thumbnails are the same size for easy scanning, not to scale. Click a thumbnail for its source. Reference photos may show a different brand, finish, or variant; use the written specs to order parts. An image alone cannot confirm 270° travel or electrical fit.

## Electronics

| Qty | Part | What it does on Domino | Reference |
| ---: | --- | --- | :---: |
| 1 | **ESP32-DevKitC** | Main controller. PlatformIO board `esp32dev`, Arduino framework. | <a href="https://docs.espressif.com/projects/esp-idf/en/v4.2.1/esp32/hw-reference/esp32/get-started-devkitc.html"><img src="https://docs.espressif.com/projects/esp-idf/en/v4.2.1/esp32/_images/esp32-devkitc-functional-overview.jpg" width="72" height="72" alt="Espressif ESP32 DevKitC"></a> |
| 1 | **PCA9685** 16-channel 12-bit PWM driver module | Drives the 12 servos over I2C. Channels 0-4, 7-11, 14 and 15 are used; 5 and 6 are spare. The optional antennas use 12 and 13 by default. Pulses run 500-2500 µs across 270°. | <a href="https://thepihut.com/products/adafruit-16-channel-12-bit-pwm-servo-driver-i2c-interface-pca9685"><img src="https://thepihut.com/cdn/shop/products/adafruit-16-channel-12-bit-pwm-servo-driver-i2c-interface-pca9685-adafruit-ada815-28610245951683.jpg?v=1646744041&amp;width=400" width="72" height="72" alt="PCA9685 servo driver board example"></a> |
| 1 | **SZBK07** DC-DC buck converter module (20 A class) | Steps the battery down to the servo rail. | <a href="https://hifisac.com/web/image/product.template/3431/image_1920"><img src="https://hifisac.com/web/image/product.template/3431/image_1920" width="72" height="72" alt="SZBK07 buck converter"></a> |
| 1 | Logic-rail step-down module (`V-REGULATOR` footprint) | LM2596 module. Makes all the 5 V, from the 6.5 V servo supply. It must pass the load test in DQ-03. | <img src="guides/figures/bom/lm2596.jpg" width="72" alt="LM2596 step-down module"> |
| 1 | **0-25 V voltage sensor module** | Battery voltage on ESP32 GPIO36 (`SENSOR_VP`). 5:1 on its own, 8:1 with R3 (10 kOhm) on the PCB. Calibrated in `platformio.ini`. | <a href="https://www.mathaelectronics.com/product/voltage-sensor/"><img src="https://www.mathaelectronics.com/wp-content/uploads/2020/12/VOLTAGE-SENSOR.jpg" width="72" height="72" alt="0-25 V divider board example"></a> |
| 1 | **MPU6050** (GY-521) IMU | Measures body motion and orientation. | <a href="https://www.sunfounder.com/products/3pcs-gy-521-mpu-6050-mpu6050-3-axis-accelerometer-gyroscope-module-6-dof-6-axis-accelerometer-gyroscope-sensor-module-16-bit-ad-converter-data-output-iic-i2c-for-arduino"><img src="https://www.sunfounder.com/cdn/shop/files/sunfounder-default-title-3pcs-gy-521-mpu-6050-mpu6050-3-axis-accelerometer-gyroscope-module-6-dof-6-axis-accelerometer-gyroscope-sensor-module-16-bit-ad-converter-data-output-iic-i2c-for-arduino-32536733384939.jpg?v=1768447054" width="72" height="72" alt="GY-521 MPU6050 module"></a> |
| 1 | **ACS712 current sensor module, 30 A type** | Measures battery current, on GPIO39. Not the 5 A or 20 A type. | <img src="guides/figures/bom/acs712.jpg" width="72" alt="ACS712 current sensor module"> |
| 1 | **KY-019 / HW-482** 5 V relay module | Cuts servo power completely. | <a href="https://joy-it.net/en/products/SEN-KY019"><img src="https://joy-it.net/assets/images/r/KY-019-fnpzv1srxv948k9.png" width="72" height="72" alt="Representative KY-019 relay module"></a> |
| 1 | **SpeedyBee Nano 2.4 GHz ExpressLRS receiver** (ESP8285) | CRSF link, wired to the ESP32's UART2 RX. | <a href="https://ekran.in.ua/p2400745421-priemnik-upravleniya-elrs.html"><img src="https://images.prom.ua/6348496962_w640_h640_6348496962.jpg" width="72" height="72" alt="SpeedyBee Nano 2.4 GHz ELRS receiver"></a> |
| 1 | **2.4 GHz ExpressLRS transmitter** | Any unit compatible with the receiver; for USB control in Studio, use one that supports USB joystick/HID mode. Boxer shown as an example. | <a href="https://radiomasterrc.com/products/boxer-radio-controller-m2"><img src="https://radiomasterrc.com/cdn/shop/files/BOXER-001.jpg" width="72" height="72" alt="RadioMaster Boxer, ELRS radio example"></a> |
| 1 | XT60PW battery connector | For PCB V1.2B. | <a href="https://jlcpcb.com/partdetail/XT60PW-M/C98732"><img src="https://rs.jlcpcb.com/smt-static/inner/image/component/8821985508256256000-C98732/C98732-%E6%AD%A3%E9%9D%A2.jpg" width="72" height="72" alt="XT60PW right-angle connector"></a> |
| 1 | **Power switch**, 19 mm, latching | Your choice of model, for example from AliExpress or Amazon. Contacts rated for 15 A or more at 16.8 V DC. | <img src="guides/figures/bom/main_switch.jpg" width="72" alt="19 mm panel switch"> |
| 9 | Resistors, 1 % | R1 6.8k, R2 5.1k, R3 10k, R4 R6 R8 R9 1k, R5 R7 2k | <img src="guides/figures/bom/signal_parts.jpg" width="72" alt="Resistors and ceramic capacitor"> |
| 2 | Ceramic capacitor, 100 nF | C1, C2 | |
| 1 | Electrolytic capacitor, 1500 uF, 16 V, low ESR | C3, on the servo supply | <img src="guides/figures/bom/capacitor.jpg" width="72" alt="1500 uF capacitor"> |
| 2 | In-line blade fuse holder | F1 with 15 A in the battery lead, F2 with 3 A in the wire to 5VA IN | <img src="guides/figures/bom/fuse_holder.jpg" width="72" alt="Blade fuse holder"> |

Build notes: The IMU and current sensor are required for the intended build even if omitted from an earlier prototype. The IMU needs the firmware IMU feature enabled. The firmware also supports an INA226, which PCB V1.2B does not carry.

## Actuators

| Qty | Part | Used for | Reference |
| ---: | --- | --- | :---: |
| 4 | 270° digital metal-gear servo, **DS3240 (40 kg-class)** | Shoulders (hip joint of each leg) | <a href="https://www.zennixtek.com/products/dsservo-ds3240-sg-servo-motor"><img src="https://www.zennixtek.com/cdn/shop/files/DSSERVODS3240SGServoMotor-main-002.webp?v=1786102876" width="72" height="72" alt="DSServo DS3240 hip servo"></a> |
| 8 | 270° digital metal-gear servo, **DS3230 (30 kg-class)** | Upper and lower leg drives | <a href="images/bom/ds3230.jpg"><img src="images/bom/ds3230.jpg" width="72" height="72" alt="DSServo DS3230 leg servo"></a> |

## Power

| Qty | Part | Notes | Reference |
| ---: | --- | --- | :---: |
| 1 | **1500 mAh 4S LiPo with XT60 plug** | One pack only, up to 76 x 37 x 37 mm. The rear holder is the standard place; the front one is an option with a longer lead (DQ-02). Never connect two. Put fuse F1, 15 A, in its plus wire. Connect it after the checks in DQ-05. | <a href="https://chinahobbyline.com/"><img src="https://chinahobbyline.com/cdn/shop/products/2_02020be5-f933-4414-afdb-c91c9774f51f_700x700.jpg?v=1754031281" width="72" height="72" alt="Example CNHL 1500 mAh 4S pack; check exact series and connector"></a> |

## Mechanics

| Part group | Reference |
| --- | :---: |
| Carbon-fibre rods and tubes for the frame rails and leg members | <a href="https://www.easycomposites.co.uk/8mm-woven-finish-carbon-fibre-tube"><img src="https://media.easycomposites.co.uk/products/CFT-WF-8-6-Woven-Finish-Carbon-Fibre-Tube-8mm-6mm.jpg" width="72" height="72" alt="Example 8 × 6 mm carbon tube"></a> |
| 3D-printed electronics cage, servo mounts, joints and clamps | <a href="images/domino-electronics-cage.jpg"><img src="images/domino-electronics-cage.jpg" width="72" height="72" alt="Domino prototype electronics cage"></a> |
| Four-bar leg linkage and mechanical hardware | <a href="images/domino-linkage-side.jpg"><img src="images/domino-linkage-side.jpg" width="72" height="72" alt="Domino prototype linkage side view"></a> |
| Rounded feet | <a href="images/domino-master.jpg"><img src="images/domino-master.jpg" width="72" height="72" alt="Domino prototype showing its feet"></a> |

### Carbon tube cut list

Use 8 mm OD × 6 mm ID tube. If buying 500 mm stock, start with nine lengths.

| Qty | Cut length | Use |
| ---: | ---: | --- |
| 4 | 500 mm | Body rails |
| 4 | 150 mm | Upper-leg tubes |
| 4 | 150 mm | Carbon linkage rods |
| 4 | 200 mm | Lower-leg tubes |

The [CAD page](../cad/README.md#printed-parts) lists every printed part and how many you need. See the [fastener shopping list and exploded assembly views](fasteners.md) for every screw, nut, washer, bearing and spacer.

The prototype wiring notes specify 14 AWG for the short converter input leads. This is not a wire-sizing recommendation for the entire harness.

The full CAD (STEP, STL, URDF and USD) is in the repository; see the [CAD design notes](cad-design.md).

## Servo channels

The lower drive servo turns the upper leg. The upper drive servo turns the drive arm, which moves the lower leg.

| Leg | Hip servo | Lower drive servo | Upper drive servo |
| --- | ---: | ---: | ---: |
| Front-left (FL) | 0 | 1 | 2 |
| Front-right (FR) | 3 | 4 | 15 |
| Back-left (BL) | 14 | 7 | 8 |
| Back-right (BR) | 9 | 10 | 11 |

## Still to verify before a hardware build

- PCB V1.2B on a real board: 5 V regulator under load, fuses F1 (15 A) and F2 (3 A), battery and current readings, relay heat, and wire sizes for the complete harness.
- The power switch you choose: 19 mm, latching, contacts rated for 15 A or more at 16.8 V DC.
- Actual screen and depth-sensor board fit, and measured assembled mass. Simulation mass is not a scale measurement.
- Record the fitted variants and actual measurements in the [as-built record](build-record-template.md).

The first-use checks are in [DQ-05](guides/pdf/Domino-DQ-05-Calibration-and-First-Power-Up-PCB-V1.2B.pdf).
