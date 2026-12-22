# DAQ Prototype v2

ESP32-S3 firmware for Team Karting Manipal's electric kart data-acquisition prototype. The transmitter reads Hall speed/RPM, MPU6050 or MPU6500 motion data, and BMS telemetry via CAN/TWAI. It logs to microSD, sends telemetry to a LoRa receiver via RYLR993 modules, and retains the existing ESP-NOW dashboard packet format.

| Folder | Purpose |
| --- | --- |
| [Transmitter](Transmitter/) | On-kart sensor acquisition, SD logging, and telemetry |
| [Receiver](Receiver/) | LoRa ground receiver with serial diagnostics |
| [Display](Display/) | ESP-NOW dashboard sketch; the original dashboard/LCD files are not included |

## Dashboard and design references

![Powered-on kart dashboard showing demo readings](docs/media/dashboard-demo.jpg)

*Dashboard bench demo. The display is in demo mode; the values shown are not a track log.*

### DAQ wiring schematic

[![DAQ wiring schematic](docs/media/daq-wiring-schematic.jpg)](docs/media/daq-wiring-schematic.jpg)

### Kart electrical system flowchart

[![Kart electrical system flowchart showing how the DAQ connects to the wider powertrain and electrical system](docs/media/kart-system-flowchart.jpg)](docs/media/kart-system-flowchart.jpg)

## How the data moves

![Signal flow: Hall, IMU and CAN BMS inputs feed the ESP32-S3, which logs to microSD and sends data over LoRa and ESP-NOW](docs/daq-v2-signal-flow.svg)

For the earlier build, see [DAQ Prototype v1](https://github.com/00REHAN/GOKART-DAQ-PROT1).

## Hardware photo gallery

Sourced reference images, not photos of the assembled kart. Where the ZIP doesn’t identify an exact model, the photo is labeled as an example. The MPU-6050 and MPU-6500 are alternatives, not two required sensors.

| Component | Component | Component |
| :---: | :---: | :---: |
| [<img src="https://upload.wikimedia.org/wikipedia/commons/3/36/ESP32-S3_on_paper.jpg" alt="ESP32-S3 controller" width="170">](https://commons.wikimedia.org/wiki/File:ESP32-S3_on_paper.jpg)<br>**ESP32-S3 controller**<br>Primary controller for data acquisition. Photo shows a representative ESP32-S3 board; the exact carrier and receiver board revisions are not specified.<br>[Photo source: VectorVoyager, CC BY-SA 4.0](https://commons.wikimedia.org/wiki/File:ESP32-S3_on_paper.jpg) | [<img src="https://upload.wikimedia.org/wikipedia/commons/f/f1/GY-521_MPU-6050_Module_3_Axis_Gyroscope_%2B_Accelerometer_0487.jpg" alt="MPU-6050 breakout" width="170">](https://commons.wikimedia.org/wiki/File:GY-521_MPU-6050_Module_3_Axis_Gyroscope_%2B_Accelerometer_0487.jpg)<br>**MPU-6050 breakout**<br>One of the two supported accelerometer/gyroscope options. Photo shows a GY-521 breakout as an example.<br>[Photo source: Nevit Dilmen, CC BY-SA 3.0](https://commons.wikimedia.org/wiki/File:GY-521_MPU-6050_Module_3_Axis_Gyroscope_%2B_Accelerometer_0487.jpg) | [<img src="https://www.macfactory.in/cdn/shop/files/mpu-6500-mpu6500-qfn-24-ic-800x800.jpg?v=1737892534" alt="MPU-6500" width="170">](https://www.macfactory.in/products/mpu-6500-mpu6500-qfn-24-ic)<br>**MPU-6500**<br>The alternate accelerometer/gyroscope supported by the firmware. The image shows the IC, not a breakout.<br>[Photo source: MAC Factory](https://www.macfactory.in/products/mpu-6500-mpu6500-qfn-24-ic) |
| [<img src="https://www.waveshare.com/media/catalog/product/s/n/sn65hvd230-can-board_l_1_5.jpg" alt="SN65HVD230 CAN transceiver" width="170">](https://www.waveshare.com/product/sn65hvd230-can-board.htm)<br>**SN65HVD230 CAN transceiver**<br>Interfaces the transmitter to the kart’s BMS CAN bus. Photo shows a representative breakout board.<br>[Photo source: Waveshare](https://www.waveshare.com/product/sn65hvd230-can-board.htm) | [<img src="https://aimg8.dlssyht.cn/u/2008617/product/9803/19604979_1742807400.jpg" alt="Yanyang CAN BMS" width="170">](https://www.yybms.com/products/57443902.html)<br>**Yanyang CAN BMS**<br>Supplies pack and cell telemetry. The firmware identifies Yanyang; the pictured model is an example, not a confirmed part number.<br>[Photo source: Yanyang](https://www.yybms.com/products/57443902.html) | [<img src="https://sc-a.digikeyassets.com/-/media/Images/Product%20Highlights/s/Standex-Meder%20Electronics/Gear%20Tooth%20Sensors/standex-electronics-gear-tooth-sensors-lrg.jpg?la=en&amp;ts=7bcfa809-05de-4520-ae49-f2c54fc80cff" alt="Hall-effect speed sensor" width="170">](https://www.digikey.com/en/product-highlight/s/standex-meder-electronics/gear-tooth-sensors)<br>**Hall-effect speed sensor**<br>Supplies pulses for RPM and speed. The exact sensor model is not specified; the photo shows examples of Hall-effect speed sensors.<br>[Photo source: Standex Electronics via DigiKey](https://www.digikey.com/en/product-highlight/s/standex-meder-electronics/gear-tooth-sensors) |
| [<img src="https://mm.digikey.com/Volume0/opasdata/d220001/medias/images/5781/MFG_RYLR993.jpg" alt="REYAX RYLR993 LoRa radio" width="170">](https://reyax.com/product/LoRa/RYLR993)<br>**REYAX RYLR993 LoRa radio**<br>The transmitter and ground receiver each use an RYLR993 radio. The image shows the radio module itself.<br>[Photo source: REYAX, image via DigiKey](https://reyax.com/product/LoRa/RYLR993) | [<img src="https://upload.wikimedia.org/wikipedia/commons/e/e8/SanDisk_Ultra_microSDHC_card%2C_32GB.png" alt="microSD card" width="170">](https://commons.wikimedia.org/wiki/File:SanDisk_Ultra_microSDHC_card%2C_32GB.png)<br>**microSD card**<br>Removable storage for CSV logs in the transmitter board’s onboard slot. Brand and capacity shown are examples.<br>[Photo source: Paowee, CC BY-SA 4.0](https://commons.wikimedia.org/wiki/File:SanDisk_Ultra_microSDHC_card%2C_32GB.png) | [<img src="https://www.waveshare.com/img/devkit/ESP32-S3-Touch-LCD-4.3/ESP32-S3-Touch-LCD-4.3-details-1.jpg" alt="Waveshare ESP32-S3 LCD dashboard" width="170">](https://www.waveshare.com/esp32-s3-touch-lcd-4.3.htm)<br>**Waveshare ESP32-S3 LCD dashboard**<br>Receives the dashboard feed over ESP-NOW. The pictured 4.3-inch board is a reference example; the exact display model is not specified in this ZIP.<br>[Photo source: Waveshare](https://www.waveshare.com/esp32-s3-touch-lcd-4.3.htm) |

## Setup

Open each `.ino` from its own folder in Arduino IDE with the ESP32 Arduino core. Use the matching v2 transmitter and receiver together. See [the original setup notes](READ_ME.txt) for dependencies, wiring, calibration, and logging behavior, and [the CSV header](CSV_HEADER.txt) for the log fields.

The original notes report host-side C++ tests, not an ESP32 build or physical-board test.

## Credits

- Mohammed Rehan Saleem ([@00REHAN](https://github.com/00REHAN))
- Arnav Nagar ([@arnav-nagar](https://github.com/arnav-nagar))
- Mattupalli Santosha Sai Akshit ([@akshitmattupalli](https://github.com/akshitmattupalli))
