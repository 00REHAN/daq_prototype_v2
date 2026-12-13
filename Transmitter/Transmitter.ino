#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_err.h>
#include "driver/twai.h"
#include "Telemetry.h"
#include "RadioConfig.h"
#include "Rylr993.h"
#include "ServiceClock.h"
#include "HallRPM.h"
#include "VehicleSpeed.h"
#include "MpuSensor.h"
#include "SdLogger.h"
#include "SerialView.h"
#include "BatteryCells.h"
// =====================================================
// EXISTING WORKING CAN WIRING — PRESERVED
// =====================================================
// ESP32-S3 GPIO 5 -> SN65HVD230 D/TXD
// ESP32-S3 GPIO 4 <- SN65HVD230 R/RXD
// CANH -> BMS CANH; CANL -> BMS CANL; GND common
static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_4;
// ESP-NOW settings. These must match the Waveshare receiver.
static constexpr uint8_t ESPNOW_CHANNEL = 1;
static const uint8_t DISPLAY_MAC[6] = {
    0xE4, 0xB0, 0x63, 0xBA, 0x84, 0xC0
};
// Yanyang BMS extended ID format: 0x18FFFFSA (SA is the low byte).
static constexpr uint32_t BMS_ID_MASK  = 0x1FFFFF00UL;
static constexpr uint32_t BMS_ID_VALUE = 0x18FFFF00UL;
static constexpr uint32_t BMS_FRESHNESS_TIMEOUT_MS = 1500;
static constexpr uint32_t STATUS_INTERVAL_MS = 2000;
// RadioConfig.h from the ZIP supplies GPIO18/17, UART baud, LoRa address,
// frequency, parameters, power and intervals. Keep that file beside this sketch.
HardwareSerial LoRaSerial(1);
Rylr993 radio(LoRaSerial);
HallRPM hall;
MpuSensor mpu;
SdLogger sdLogger;
uint32_t lastLogMs = 0;
bool loggingStopped = false;
bool mpuTaskReady = false;
uint32_t imuQueued = 0, imuOversize = 0;
BatteryCells cells;
CellSender cellSender;
bool nextLoRaSlotCells = false;
uint32_t lastCellQueryMs=0, cellQueries=0, cellQueryErrors=0, cellChunksQueued=0;
ServiceClock serviceClock;
bool clockReady = false, started = false, hallReady = false;
uint32_t bootAt = 0;
static_assert(HALL_PIN != int(CAN_TX_PIN) && HALL_PIN != int(CAN_RX_PIN) &&
              HALL_PIN != LORA_TX_PIN && HALL_PIN != LORA_RX_PIN,
              "Hall GPIO conflicts with CAN or LoRa");
constexpr int ALL_PINS[] = {int(CAN_TX_PIN), int(CAN_RX_PIN), HALL_PIN,
    LORA_RX_PIN, LORA_TX_PIN, MPU_SDA_PIN, MPU_SCL_PIN, SD_CS_PIN, SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN};
// C++11 constexpr functions require a single return statement.
constexpr bool pinsUniqueAt(unsigned i, unsigned j) {
    return i >= sizeof(ALL_PINS)/sizeof(ALL_PINS[0]) ? true
        : j >= sizeof(ALL_PINS)/sizeof(ALL_PINS[0]) ? pinsUniqueAt(i + 1, i + 2)
        : ALL_PINS[i] != ALL_PINS[j] && pinsUniqueAt(i, j + 1);
}
constexpr bool pinsUnique() { return pinsUniqueAt(0, 1); }
static_assert(pinsUnique(), "SPI, Hall, CAN or LoRa pins overlap");
TelemetryPacket telemetry = {};
bool bmsDataReceived = false;
bool canReady = false;
bool espNowReady = false;
uint32_t lastBmsMs = 0;
uint32_t lastEspNowMs = 0;
uint32_t lastLoRaMs = 0;
uint32_t lastStatusMs = 0;
uint32_t sampleSequence = 0;
uint32_t validBmsFrames = 0;
uint32_t otherCanFrames = 0;
uint32_t espNowQueued = 0;
uint32_t espNowErrors = 0;
uint32_t loRaQueued = 0;
uint32_t loRaSkipped = 0;
bool initCAN() {
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    g.rx_queue_len = 64;
    g.tx_queue_len = 2;
    twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    esp_err_t err = twai_driver_install(&g, &timing, &filter);
    if (err != ESP_OK) {
        Serial.printf("[CAN] Driver install failed: %s\n", esp_err_to_name(err));
        return false;
    }
    err = twai_start();
    if (err != ESP_OK) {
        Serial.printf("[CAN] Start failed: %s\n", esp_err_to_name(err));
        twai_driver_uninstall();
        return false;
    }
    Serial.printf("[CAN] READY, 500 kbps, TX GPIO %d, RX GPIO %d\n",
                  int(CAN_TX_PIN), int(CAN_RX_PIN));
    return true;
}

bool initESPNow() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_err_t err = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) {
        Serial.printf("[ESP-NOW] Channel setup failed: %s\n", esp_err_to_name(err));
        return false;
    }
    Serial.printf("[ESP-NOW] Sender MAC: %s\n", WiFi.macAddress().c_str());
    err = esp_now_init();
    if (err != ESP_OK) {
        Serial.printf("[ESP-NOW] Init failed: %s\n", esp_err_to_name(err));
        return false;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, DISPLAY_MAC, sizeof(DISPLAY_MAC));
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    err = esp_now_add_peer(&peer);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
        Serial.printf("[ESP-NOW] Adding display failed: %s\n", esp_err_to_name(err));
        return false;
    }
    Serial.println("[ESP-NOW] READY; peer added on channel 1");
    return true;
}

void processCANFrame(const twai_message_t &msg) {
    if (!msg.extd || msg.rtr || msg.data_length_code != 8) {
        ++otherCanFrames;
        return;
    }
    if ((msg.identifier & BMS_ID_MASK) != BMS_ID_VALUE) {
        ++otherCanFrames;
        return;
    }
    const uint8_t *d = msg.data;
    if (!cells.accepts(uint8_t(msg.identifier),d,millis())) {++otherCanFrames;return;}
    cells.observe(d,millis());
    // DATA[0] = 0 is the BMS battery-overview heartbeat.
    if (d[0] != 0 || d[5] > 100) {
        ++otherCanFrames;
        return;
    }
    // Preserve the decoder from your previously working CAN-to-ESP-NOW code.
    const uint16_t rawVoltage = (uint16_t(d[1]) << 8) | d[2];
    const uint16_t rawCurrent = (uint16_t(d[3]) << 8) | d[4];
    const int16_t signedCurrent = static_cast<int16_t>(rawCurrent);
    telemetry.voltage = rawVoltage * 0.1f;
    telemetry.current = signedCurrent * 0.1f;
    telemetry.soc = d[5];
    telemetry.temperature = static_cast<float>(d[6]) - 40.0f;
    // BMS heartbeat must not overwrite the motor-derived speed/RPM.
    // RPM belongs to the Hall sampler; CAN frames must not overwrite it.
    bmsDataReceived = true;
    lastBmsMs = millis();
    ++validBmsFrames;
    ++sampleSequence;

}

void serviceCAN() {
    if (!canReady) return;
    // Drain received CAN frames without blocking.
    for (unsigned budget = 0; budget < 64; ++budget) {
        twai_message_t msg = {};
        if (twai_receive(&msg, 0) != ESP_OK) break;
        processCANFrame(msg);
    }

}

bool telemetryFresh(uint32_t now) {
    return bmsDataReceived &&
           static_cast<uint32_t>(now - lastBmsMs) <= BMS_FRESHNESS_TIMEOUT_MS;
}

void sendESPNow() {
    telemetry.speed = motorRpmToSpeedKmh(telemetry.rpm);
    if (!espNowReady) return;
    esp_err_t err = esp_now_send(
        DISPLAY_MAC,
        reinterpret_cast<const uint8_t *>(&telemetry),
        sizeof(telemetry));
    if (err == ESP_OK) {
        ++espNowQueued;
    } else {
        ++espNowErrors;

    }

}

void serviceCellQuery(uint32_t now) {
    cells.poll(now);
    if (!canReady||!cells.canQuery(now)||uint32_t(now-lastCellQueryMs)<CELL_QUERY_MS) return;
    lastCellQueryMs=now;
    twai_message_t request={};
    request.identifier=cells.requestId();request.extd=1;request.ss=1;
    request.data_length_code=8;request.data[0]=9;
    if (twai_transmit(&request,0)==ESP_OK) {cells.startQuery(now);++cellQueries;}
    else ++cellQueryErrors;
}

void sendLoRa(uint32_t now) {
    telemetry.speed = motorRpmToSpeedKmh(telemetry.rpm);
    MpuSnapshot snapshot = mpu.snapshot(now);
    bool baseFresh = telemetryFresh(now);
    bool imuFresh = snapshot.fresh(now);
    bool cellsAvailable=cellSender.prepare(cells.latest,now);
    if (!baseFresh && !imuFresh && !cellsAvailable) return;
    if (!radio.ready() || radio.busy()) { ++loRaSkipped; return; }
    char payload[241];
    int length;
    bool sendCells=cellsAvailable && (nextLoRaSlotCells || (!baseFresh&&!imuFresh));
    if (sendCells) {
        CellChunk chunk=cellSender.chunk(now);
        length=encodeCells(payload,sizeof(payload),chunk);
        if (length>0 && length<int(sizeof(payload)) &&
            radio.send(RECEIVER_ADDRESS,payload,size_t(length),now)) {
            cellSender.queued();nextLoRaSlotCells=false;++cellChunksQueued;++loRaQueued;
        } else ++loRaSkipped;
        return;
    }
    bool includesImu = imuFresh;
    if (baseFresh && imuFresh)
        length = encodeCombined(payload, sizeof(payload), sampleSequence, telemetry, snapshot.packet);
    else if (imuFresh)
        length = encodeImu(payload, sizeof(payload), snapshot.packet);
    else
        length = encodePayload(payload, sizeof(payload), sampleSequence, telemetry);
    if (length <= 0 || length >= int(sizeof(payload))) {
        if (includesImu) ++imuOversize;
        includesImu = false;
        // Preserve base telemetry if an unusually large IMU value cannot fit.
        if (!baseFresh) { ++loRaSkipped; return; }
        length = encodePayload(payload, sizeof(payload), sampleSequence, telemetry);
    }
    if (length > 0 && length < int(sizeof(payload)) &&
        radio.send(RECEIVER_ADDRESS, payload, size_t(length), now)) {
        ++loRaQueued;
        if (includesImu) ++imuQueued;
        if (cellsAvailable) nextLoRaSlotCells=true;

    } else ++loRaSkipped;
}

void startApplication() {
    hallReady = hall.begin(millis());
    if (!hallReady) Serial.println("[HALL] Sampler failed; RPM will stay zero.");
    Serial.println("\nTKM CAN -> ESP-NOW display + RYLR993 LoRa transmitter");
    Serial.printf("CAN pins: TX=%d RX=%d | LoRa pins: RX=%d TX=%d\n",
                  int(CAN_TX_PIN), int(CAN_RX_PIN), LORA_RX_PIN, LORA_TX_PIN);
    espNowReady = initESPNow();
    if (!espNowReady) Serial.println("[ESP-NOW] Not ready; LoRa can still operate");
    canReady = initCAN();
    if (!canReady) Serial.println("[CAN] Not ready; no live telemetry can be sent");
    radio.begin(TRANSMITTER_ADDRESS, millis());
    Serial.printf("[LoRa] Starting RYLR993, own address=%u, destination=%u\n",
                  TRANSMITTER_ADDRESS, RECEIVER_ADDRESS);
    if (!sdLogger.begin()) Serial.println("[SD] Worker startup failed; other telemetry continues.");
    mpuTaskReady = mpu.begin();
    if (!mpuTaskReady) Serial.println("[IMU] Task/timer startup failed; other telemetry continues.");
    Serial.println("[MPU6050/6500] SDA=21 SCL=15. Keep stationary for 3 seconds of gyro calibration.");
    const uint32_t now = millis();
    lastEspNowMs = now;
    lastLoRaMs = now;
    lastStatusMs = now;
}

void setup() {
    Serial.begin(115200);
    bootAt = millis();
    clockReady = serviceClock.begin();
    if (!clockReady) Serial.println("Service timer failed; reset S3.");
}

void loop() {
    if (!clockReady) { vTaskSuspend(nullptr); return; }
    serviceClock.waitForTick();
    uint32_t now = millis();
    if (!started) {
        if (uint32_t(now - bootAt) < 500) return;
        startApplication();
        started = true;
        now = millis();
    }
    if (hallReady && hall.update(now)) {
        telemetry.rpm = hall.packetRpm();
        telemetry.speed = motorRpmToSpeedKmh(telemetry.rpm);

    }
    serviceCAN();
    serviceCellQuery(millis());
    radio.poll(now);  // Poll UART/AT replies without blocking the CAN loop.
    now = millis();
    const bool fresh = telemetryFresh(now);
    for (unsigned budget=0; budget<16 && Serial.available(); ++budget) {
        int c=Serial.read();
        if(c=='s'||c=='S') {loggingStopped=true;sdLogger.requestStop();}
    }
    if (!loggingStopped && uint32_t(now-lastLogMs)>=SD_LOG_INTERVAL_MS) {
        lastLogMs=now;
        MpuSnapshot imu=mpu.snapshot(now);
        LogRecord r;
        r.ms=now;r.timestampUs=esp_timer_get_time();r.bmsValid=bmsDataReceived;r.bmsFresh=fresh;r.bmsAge=now-lastBmsMs;
        r.hallValid=hallReady;r.battery=telemetry;r.imuMask=imu.receivedMask;r.imuFresh=imu.fresh(now);
        for(unsigned i=0;i<6;++i)r.imu[i]=imu.packet.values[i];
        for(unsigned i=0;i<3;++i)r.imuAge[i]=imu.packet.ageMs[i];
        r.cells=cells.latest;r.cellAge=now-r.cells.capturedAtMs;
        sdLogger.submit(r);
    }
    // ESP-NOW: one packet per 333 ms while BMS data is fresh.
    if (static_cast<uint32_t>(now - lastEspNowMs) >= SAMPLE_INTERVAL_MS) {
        lastEspNowMs = now;
        if (fresh) sendESPNow();
    }
    // LoRa: independent interval defined in RadioConfig.h (normally 600 ms).
    if (static_cast<uint32_t>(now - lastLoRaMs) >= LORA_SEND_INTERVAL_MS) {
        lastLoRaMs = now;
        sendLoRa(now); // IMU can transmit even if battery data is stale.
    }
    if (static_cast<uint32_t>(now - lastStatusMs) >= STATUS_INTERVAL_MS) {
        lastStatusMs = now;
        telemetry.speed = motorRpmToSpeedKmh(telemetry.rpm);
        MpuSnapshot imu = mpu.snapshot(now);
        Serial.println("\n============================================================");
        Serial.printf("TRANSMITTER SUMMARY     uptime: %lu s\n", (unsigned long)(now/1000));
        printBatteryDrive(telemetry, bmsDataReceived, fresh);
        printImuView(imu.packet, imu.receivedMask==3, imu.fresh(now));
        printCellView(cells.latest,now);
        sdLogger.printStatus();
        Serial.println("\nCOMMUNICATION");
        Serial.printf("  CAN               : %s; BMS frames=%lu\n", canReady?"READY":"FAILED",(unsigned long)validBmsFrames);
        Serial.printf("  Cell queries      : %lu sent, %lu errors, %lu timeouts; count=%u SA=%u\n",
                      (unsigned long)cellQueries,(unsigned long)cellQueryErrors,(unsigned long)cells.queryTimeouts,
                      unsigned(cells.cellCount),unsigned(cells.source));
        Serial.printf("  Cell LoRa chunks  : %lu\n",(unsigned long)cellChunksQueued);
        Serial.printf("  ESP-NOW           : %s; 333 ms; queued=%lu errors=%lu\n",
                      espNowReady?"READY":"FAILED",(unsigned long)espNowQueued,(unsigned long)espNowErrors);
        Serial.printf("  LoRa              : %s; RX18/TX17; queued=%lu skipped=%lu\n",
                      radio.status(),(unsigned long)loRaQueued,(unsigned long)loRaSkipped);
        Serial.printf("  MPU IMU           : connected=%s calibrated=%s mask=%u samples=%lu reconnects=%lu\n",
                      imu.connected?"YES":"NO",imu.reportsEnabled?"YES":"NO",unsigned(imu.receivedMask),
                      (unsigned long)imu.events,(unsigned long)imu.resets);
        Serial.printf("  IMU identity      : 0x%02X (%s); I2C=0x%02X; read errors=%lu\n",
                      imu.identity,imu.identity==0x70?"MPU6500":imu.identity==0x68?"MPU6050":"UNKNOWN",
                      imu.address,(unsigned long)imu.errors);
        if (radio.failed()) Serial.printf("  LoRa fault        : %s\n", radio.lastError());
        Serial.println("  Queued counts indicate local acceptance, not delivery ACK.");
        Serial.println("============================================================\n");
    }
}
