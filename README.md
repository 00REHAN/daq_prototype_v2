# DAQ Prototype v2

ESP32-S3 firmware for Team Karting Manipal's electric kart data-acquisition prototype. The transmitter reads Hall speed/RPM, MPU6050 or MPU6500 motion data, and BMS telemetry via CAN/TWAI. It logs to microSD, sends telemetry to a LoRa receiver via RYLR993 modules, and retains the existing ESP-NOW dashboard packet format.

| Folder | Purpose |
| --- | --- |
| [Transmitter](Transmitter/) | On-kart sensor acquisition, SD logging, and telemetry |
| [Receiver](Receiver/) | LoRa ground receiver with serial diagnostics |
| [Display](Display/) | ESP-NOW dashboard sketch; the original dashboard/LCD files are not included |

Open each `.ino` from its own folder in Arduino IDE with the ESP32 Arduino core. Use the matching v2 transmitter and receiver together. See [the original setup notes](READ_ME.txt) for dependencies, wiring, calibration, and logging behavior, and [the CSV header](CSV_HEADER.txt) for the log fields.

The original notes report host-side C++ tests, not an ESP32 build or physical-board test.
