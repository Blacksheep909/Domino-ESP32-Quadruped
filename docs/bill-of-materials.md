# Bill of materials

Parts for the intended Domino build, with notes where the prototype differs. The electronics are the same family as my earlier
[SpotMicroESP32 Nitro build](https://github.com/Blacksheep909/SpotMicroESP32-Nitro-Fork), whose parts come from
Michael Kubina's [SpotMicroESP32 bill of material](https://github.com/michaelkubina/SpotMicroESP32/#bill-of-material).
Domino's own board, [PCB V1.1B](../hardware/pcb/domino-quadruped-pcb-v1.1b), is a cleaned-up
version of that layout with extra headers.

![Domino PCB V1.1B layout](images/domino-pcb-1.png)

Thumbnails are the same size for easy scanning, not to scale. Click a thumbnail for its source. Reference photos may show a different brand, finish, or variant; use the written specs to order parts. An image alone cannot confirm 270° travel or electrical fit.

## Electronics

| Qty | Part | What it does on Domino | Reference |
| ---: | --- | --- | :---: |
| 1 | **ESP32-DevKitC** | Main controller. PlatformIO board `esp32dev`, Arduino framework. | <a href="https://docs.espressif.com/projects/esp-idf/en/v4.2.1/esp32/hw-reference/esp32/get-started-devkitc.html"><img src="https://docs.espressif.com/projects/esp-idf/en/v4.2.1/esp32/_images/esp32-devkitc-functional-overview.jpg" width="72" height="72" alt="Espressif ESP32 DevKitC"></a> |
| 1 | **PCA9685** 16-channel 12-bit PWM driver module | Drives the 12 servos over I2C. Channels 0-4, 7-11, 14 and 15 are used; 5, 6, 12 and 13 are free. Pulses run 500-2500 µs across 270°. | <a href="https://thepihut.com/products/adafruit-16-channel-12-bit-pwm-servo-driver-i2c-interface-pca9685"><img src="https://thepihut.com/cdn/shop/products/adafruit-16-channel-12-bit-pwm-servo-driver-i2c-interface-pca9685-adafruit-ada815-28610245951683.jpg?v=1646744041&amp;width=400" width="72" height="72" alt="PCA9685 servo driver board example"></a> |
| 1 | **SZBK07** DC-DC buck converter module (20 A class) | Steps the battery down to the servo rail. | <a href="https://hifisac.com/web/image/product.template/3431/image_1920"><img src="https://hifisac.com/web/image/product.template/3431/image_1920" width="72" height="72" alt="SZBK07 buck converter"></a> |
| 1 | Logic-rail step-down module (`V-REGULATOR` footprint) | 5 V for the ESP32 and the modules, as in the SpotMicro design. | <a href="https://www.pololu.com/product/2831"><img src="https://a.pololu-files.com/picture/0J6002.1200x627.jpg?f14365599f7afb5d22a84d245c638ad3" width="72" height="72" alt="Example regulated step-down module; not a fit recommendation"></a> |
| 1 | **0-25 V voltage sensor module** | Battery voltage on ESP32 GPIO36 (`SENSOR_VP`). Nominal 5:1 divider, calibrated in `platformio.ini`. | <a href="https://www.mathaelectronics.com/product/voltage-sensor/"><img src="https://www.mathaelectronics.com/wp-content/uploads/2020/12/VOLTAGE-SENSOR.jpg" width="72" height="72" alt="0-25 V divider board example"></a> |
| 1 | **MPU6050** (GY-521) IMU | Measures body motion and orientation. | <a href="https://www.sunfounder.com/products/3pcs-gy-521-mpu-6050-mpu6050-3-axis-accelerometer-gyroscope-module-6-dof-6-axis-accelerometer-gyroscope-sensor-module-16-bit-ad-converter-data-output-iic-i2c-for-arduino"><img src="https://www.sunfounder.com/cdn/shop/files/sunfounder-default-title-3pcs-gy-521-mpu-6050-mpu6050-3-axis-accelerometer-gyroscope-module-6-dof-6-axis-accelerometer-gyroscope-sensor-module-16-bit-ad-converter-data-output-iic-i2c-for-arduino-32536733384939.jpg?v=1768447054" width="72" height="72" alt="GY-521 MPU6050 module"></a> |
| 1 | **Current sensor module** | Measures battery current. See the build note below before choosing a module. | <img src="images/bom/not-selected.svg" width="72" height="72" alt="Model not selected"> |
| 1 | **KY-019 / HW-482** 5 V relay module | Cuts servo power completely. | <a href="https://joy-it.net/en/products/SEN-KY019"><img src="https://joy-it.net/assets/images/r/KY-019-fnpzv1srxv948k9.png" width="72" height="72" alt="Representative KY-019 relay module"></a> |
| 1 | **SpeedyBee Nano 2.4 GHz ExpressLRS receiver** (ESP8285) | CRSF link, wired to the ESP32's UART2 RX. | <a href="https://ekran.in.ua/p2400745421-priemnik-upravleniya-elrs.html"><img src="https://images.prom.ua/6348496962_w640_h640_6348496962.jpg" width="72" height="72" alt="SpeedyBee Nano 2.4 GHz ELRS receiver"></a> |
| 1 | **Boxer** ExpressLRS transmitter | Radio control and the arm/disarm switch. | <a href="https://radiomasterrc.com/products/boxer-radio-controller-m2"><img src="https://radiomasterrc.com/cdn/shop/files/BOXER-001.jpg" width="72" height="72" alt="RadioMaster Boxer, ELRS radio example"></a> |
| 1 | XT60PW battery connector, buzzer and LED headers | Provided by PCB V1.1B. | <a href="https://jlcpcb.com/partdetail/XT60PW-M/C98732"><img src="https://rs.jlcpcb.com/smt-static/inner/image/component/8821985508256256000-C98732/C98732-%E6%AD%A3%E9%9D%A2.jpg" width="72" height="72" alt="Example XT60PW right-angle connector; other headers not pictured"></a> |

Build notes: The IMU and current sensor are required for the intended build even if omitted from an earlier prototype. The IMU needs the firmware IMU feature enabled. INA226 with an external shunt is supported by the firmware, but the current-sensor module and rating are not yet specified for the prototype power path.

## Actuators

| Qty | Part | Used for | Reference |
| ---: | --- | --- | :---: |
| 4 | 270° digital metal-gear servo, **DS3240 (40 kg-class)** | Shoulders (hip joint of each leg) | <a href="https://www.zennixtek.com/products/dsservo-ds3240-sg-servo-motor"><img src="https://www.zennixtek.com/cdn/shop/files/DSSERVODS3240SGServoMotor-main-002.webp?v=1786102876" width="72" height="72" alt="DSServo DS3240 hip servo"></a> |
| 8 | 270° digital metal-gear servo, **DS3230 (30 kg-class)** | Upper and lower leg drives | <a href="images/bom/ds3230.jpg"><img src="images/bom/ds3230.jpg" width="72" height="72" alt="DSServo DS3230 leg servo"></a> |

## Power

| Qty | Part | Notes | Reference |
| ---: | --- | --- | :---: |
| 2 | **CNHL 1500 mAh 4S LiPo** | Treated electrically as one 4S pack. A recorded session read 14.5-15.3 V. | <a href="https://chinahobbyline.com/"><img src="https://chinahobbyline.com/cdn/shop/products/2_02020be5-f933-4414-afdb-c91c9774f51f_700x700.jpg?v=1754031281" width="72" height="72" alt="Example CNHL 1500 mAh 4S pack; check exact series and connector"></a> |

## Mechanics

| Part group | Reference |
| --- | :---: |
| Carbon-fibre rods and tubes for the frame rails and leg members | <a href="https://www.easycomposites.co.uk/8mm-woven-finish-carbon-fibre-tube"><img src="https://media.easycomposites.co.uk/products/CFT-WF-8-6-Woven-Finish-Carbon-Fibre-Tube-8mm-6mm.jpg" width="72" height="72" alt="Example 8 × 6 mm carbon tube"></a> |
| 3D-printed electronics cage, servo mounts, joints and clamps | <a href="images/domino-electronics-cage.jpg"><img src="images/domino-electronics-cage.jpg" width="72" height="72" alt="Domino prototype electronics cage"></a> |
| Four-bar leg linkage and mechanical hardware | <a href="images/domino-linkage-side.jpg"><img src="images/domino-linkage-side.jpg" width="72" height="72" alt="Domino prototype linkage side view"></a> |
| Rounded feet | <a href="images/domino-master.jpg"><img src="images/domino-master.jpg" width="72" height="72" alt="Domino prototype showing its feet"></a> |

### Prototype dimensions and fasteners

The v10 build notes specify 8 mm OD × 6 mm ID carbon tube. Cut four 500 mm body rails, four 150 mm upper-leg tubes, four 150 mm linkage rods and four 200 mm lower-leg tubes.

| Location | Fasteners or hardware | Reference |
| --- | --- | :---: |
| Leg drives and clamps | M3 × 8 low-head, M3 × 14, M3 × 18, M3 × 20, M3 × 30 and M3 × 40; use the assembly locations, not length alone | <a href="https://monsterbolts.com/products/socket-cap-b12-9-m3"><img src="https://monsterbolts.com/cdn/shop/products/2019_M8_SHCS_Hero_8babeef7-0a7f-4c4c-8839-b61aee1ca21b.jpg?v=1756749440" width="72" height="72" alt="Representative socket-head screw; see table for lengths"></a> |
| Face plate | Six M3 × 20 countersunk screws | <a href="https://hi-line.com/m3-50-x-20-mm-flat-head-socket-cap-screw-black-finish/"><img src="https://cdn11.bigcommerce.com/s-scmrv6kkrz/images/stencil/1280x1280/products/182816/155528/m3-5-x-2-mm-flat-head-socket-cap-screw-black-finish-74835020__88969.1568390010.jpg?c=2" width="72" height="72" alt="Representative countersunk screw; see table for actual size"></a> |
| OLED bezel and depth-sensor mount | Six M2.5 × 6 and two M2 × 5 screws, respectively | <a href="https://monsterbolts.com/products/socket-cap-b12-9-m3"><img src="https://monsterbolts.com/cdn/shop/products/2019_M8_SHCS_Hero_8babeef7-0a7f-4c4c-8839-b61aee1ca21b.jpg?v=1756749440" width="72" height="72" alt="Representative socket-head screw; use specified head styles and sizes"></a> |
| Pivots | Four MR63ZZ bearings (3 × 6 × 2.5 mm) | <a href="https://lightyear.co.nz/products/plaig-3x6x2-5mm-bearing-metal-shields-mr63zz"><img src="https://lightyear.co.nz/cdn/shop/files/LYb3_156.jpg?v=1795505715" width="72" height="72" alt="MR63ZZ shielded bearing"></a> |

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
