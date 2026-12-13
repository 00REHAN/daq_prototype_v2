TKM DAQ - MPU6050/MPU6500 + CAN + HALL + ESP-NOW + LORA + SD

UPLOAD
1. Extract the ZIP into a new folder. Do not merge with an old BNO project.
2. Open Transmitter/Transmitter.ino and upload to the kart S3.
3. Upload Receiver/Receiver.ino to the LoRa receiver. Both ends need this version:
   MPU6050/MPU6500 packets use IMU2/TKM3 so old BNO packets cannot be misinterpreted.
4. Existing Waveshare display firmware can stay installed. ESP-NOW keeps its
   original 24-byte voltage/current/SOC/temp/speed/RPM layout, every 333 ms
   while BMS readings are fresh. IMU and cells go over LoRa, not ESP-NOW.
5. Serial Monitor: 115200 baud. Keep the MPU6050/MPU6500 stationary for approximately
   3 seconds after detection for automatic gyro bias calibration.

DEPENDENCIES
ESP32 Arduino core, including Wire, SPI, SD, TWAI, ESP-NOW and FreeRTOS.
No MPU6050/MPU6500 or BNO085 library is required. The MPU driver uses checked I2C
register reads, WHO_AM_I verification, and retries detection every 2 seconds.
The included Display sketch still needs the user's original dashboard/LCD files.
Host C++11 tests passed; no full ESP32 toolchain build or physical-board test
was available. Select the same board settings used for your working SD firmware.

NON-OVERLAPPING TRANSMITTER WIRING (ESP32-S3 GPIO numbers)
MPU6050/MPU6500 SDA -> GPIO21; SCL -> GPIO15
MPU6050/MPU6500 VCC/VIN -> 3.3V; GND -> GND; AD0 -> GND (0x68)
MPU6050/MPU6500 INT, XDA, XCL -> leave unconnected. Code also probes address 0x69.
Use a breakout designed for 3.3V power/logic. SDA/SCL need pullups to 3.3V;
most breakout boards include them. If absent, add 4.7k ohm from each to 3.3V.
Remove all old BNO085 wiring. No CS, reset or interrupt connection is needed.
GPIO16, 7, 8 and 9 are now freed. Do not use GPIO35-37 on the N16R8 module.

CAN: GPIO5 -> SN65HVD230 D/TXD; GPIO4 <- SN65HVD230 R/RXD.
SN65HVD230 VCC -> 3.3V, GND common; CANH/CANL -> matching BMS bus lines.
Preserve existing working CAN termination and transceiver mode wiring.
Hall signal -> GPIO6. Preserve the working signal conditioning and ground;
GPIO must not receive a signal above 3.3V. Hall algorithm unchanged.
LoRa: GPIO18 (ESP RX) <- module TXD; GPIO17 (ESP TX) -> module RXD.
RYLR993 VDD -> 3.3V; GND common. UART9600. Receiver uses the same RX18/TX17.
Onboard SD (already wired by board): CS10, SCK12, MOSI11, MISO13.
Do not attach another peripheral to the onboard SD lines, including GPIO14.
MPU uses I2C; SD uses FSPI. All signal assignments are checked at compile time.

CSV
Exact header is in CSV_HEADER.txt. 29 columns in the requested order, 14 cells.
Serial_Number: successfully written row number starting at 1 in each file.
Timestamp: elapsed seconds since MCU boot, three decimals (not calendar time).
Speed_kmh/RPM: existing Hall result, divided by 5 pulses/rev ONCE.
Wheel radius 5.5 inches, motor-to-wheel reduction 1.59:1.
Power_W: voltage times signed current, watts (not kilowatts).
Battery_Temperature_C: BMS overview temperature, not MPU die temperature.
G_Force_X/Y/Z_g: sensor-axis acceleration divided by standard gravity; includes
static gravity. A stationary flat module should have about 1g on its vertical
axis and about 0g on the other two (sign depends on mounting).
Gyro_Angle_X/Y/Z_deg: bias-corrected BODY-AXIS angular-rate integrals since
calibration. These are not fused Euler roll/pitch/yaw or compass heading.
They drift, and compound rotations are not captured as absolute orientation.
Axes follow the MPU breakout markings; no mounting transform is applied.
For true attitude or gravity-removed vehicle acceleration, add validated sensor
fusion and a mounting calibration; those are not claimed by these columns.
Gyro +/-500 deg/s, accel +/-8g, DLPF about21Hz, nominal100Hz sampling.
Calibration needs 300 consecutive quiet samples; movement resets calibration.
Steady slow rotation cannot always be distinguished from bias: keep it still.
After disconnect or a sampling gap over100ms, angles reset and recalibrate.

Logging begins automatically if SD mount/file creation succeeds, even without
CAN, LoRa or IMU. Missing/stale battery, cell or IMU values are BLANK, not zero.
Hall values are logged when its sampler starts; wiring/calibration still matter.
Each 333ms row stores latest readings; not all 100Hz IMU samples are saved.
Cells may update only every3s and repeat across rows until stale.
New /TKM_00001.csv, /TKM_00002.csv, etc. on each boot; old files not overwritten.
Use FAT32 card installed before power-up. Volume name is arbitrary.
Send s in Serial Monitor and wait STOPPED / SAFE TO REMOVE before removal.
Reset to resume logging or retry failed SD mounting. Files flush every1s;
unexpected power loss can still lose recent data or damage the filesystem.
Queue32; a full queue drops samples and reports the dropped count.

TIMING
No explicit delay(), delayMicroseconds() or vTaskDelay() in project source.
Timer notifications schedule worker tasks; Wire has a bounded10ms timeout.
I2C/SD library calls can block their worker task. This is not hard real-time.
CAN and Hall operation remain independent of the MPU/SD workers.
LoRa schedule/settings preserved in RadioConfig.h; local queue success is not
an acknowledgement that the other node/display received the data.

DIAGNOSTICS
MPU connected=NO: no verified device/configuration at0x68/0x69; inspect power,
ground, SDA/SCL, pullups. It retries automatically; no CAN dependency.
connected=YES calibrated=NO: keep stationary until calibration finishes.
LoRa NOT READY/AT timeout: local UART/module setup fault; no LoRa sends yet.
CAN READY alone means controller startup; increasing BMS frames proves input.
SD LOGGING with increasing row count confirms file writes were accepted.

UPDATE: WHO_AM_I 0x70 selects MPU6500, including ACCEL_CONFIG2=0x04.
WHO_AM_I 0x68 selects MPU6050. Other IDs are rejected.
Wire.requestFrom uses explicit uint8_t/size_t/bool arguments for core2.0.17.
Transmitter status shows detected ID and I2C read errors.
LoRa AT timeout is independent of this fix; UART wiring/power still need checking.
