#include <Arduino.h>
#include "Telemetry.h"
#include "LoRaPackets.h"
#include "SerialView.h"
#include "Rylr993.h"
#include "ServiceClock.h"

HardwareSerial LoRaSerial(1);
Rylr993 radio(LoRaSerial);
ServiceClock serviceClock;
bool clockReady = false;
bool applicationStarted = false;
bool haveData = false;
bool stalePrinted = false;
uint32_t bootAt = 0;
uint32_t lastStatusMs = 0;
uint32_t lastDataMs = 0;
uint32_t validPackets = 0;
uint32_t rejectedPackets = 0;
uint32_t imuPackets = 0, lastImuMs = 0;
bool haveImu = false, imuStalePrinted = false;
TelemetryPacket batteryCache = {};
ImuPacket imuCache;
CellRx cellRx;
uint32_t lastBatterySequence = 0, ignoredSenders = 0;
int lastRssi = 0;
float lastSnr = 0;

void onRadioLine(const char *line) {
    if (strncmp(line, "+RCV=", 5) != 0 || !radio.ready()) return;
    char payload[241];
    uint16_t sender = 0; int rssi = 0; float snr = 0;
    if (!decodeRadioEnvelope(line, sender, payload, sizeof(payload), rssi, snr)) {
        ++rejectedPackets; return;
    }
    if (sender != TRANSMITTER_ADDRESS) {
        ++ignoredSenders; return;
    }
    if (strncmp(payload,"CELL1,",6)==0) {
        CellChunk chunk;
        if (!decodeCells(payload,chunk)||!cellRx.accept(chunk,millis())) {++rejectedPackets;return;}
        lastRssi=rssi;lastSnr=snr;
        return;
    }
    TelemetryPacket p = {}; ImuPacket imu;
    uint32_t seq = 0; bool hasBattery = false, hasImu = false;
    if (!decodeRadioPayload(payload, hasBattery, hasImu, seq, p, imu)) {
        ++rejectedPackets; return;
    }
    uint32_t now = millis();
    lastRssi = rssi; lastSnr = snr;
    if (hasBattery) {
        ++validPackets; haveData = true; stalePrinted = false; lastDataMs = now;
        batteryCache = p; lastBatterySequence = seq;
    }
    if (hasImu) {
        ++imuPackets; haveImu = true; imuStalePrinted = false; lastImuMs = now;
        imuCache = imu;
    }

}

void setup() {
    Serial.begin(115200);
    bootAt = millis();
    clockReady = serviceClock.begin();
    if (!clockReady) Serial.println("1 ms timer startup failed; reset this S3.");
}

void loop() {
    if (!clockReady) { vTaskSuspend(nullptr); return; }
    serviceClock.waitForTick();
    uint32_t now = millis();
    if (!applicationStarted) {
        if ((uint32_t)(now - bootAt) < 1000) return;
        Serial.println("\nTKM MPU6050/6500 + battery/drive LoRa receiver, address 2; RX18 TX17");
        radio.begin(RECEIVER_ADDRESS, now, onRadioLine);
        applicationStarted = true;
    }
    radio.poll(now);
    now = millis();
    if ((uint32_t)(now - lastStatusMs) >= 2000) {
        lastStatusMs = now;
        bool baseFresh = haveData && uint32_t(now - lastDataMs) <= 2000;
        bool imuFresh = haveImu && uint32_t(now - lastImuMs) <= 2000;
        Serial.println("\n============================================================");
        Serial.printf("RECEIVER SUMMARY        uptime: %lu s\n", (unsigned long)(now/1000));
        printBatteryDrive(batteryCache, haveData, baseFresh);
        printImuView(imuCache, haveImu, imuFresh);
        printCellView(cellRx.complete,now);
        Serial.println("\nCOMMUNICATION");
        Serial.printf("  LoRa              : %s; RX18/TX17\n", radio.status());
        Serial.printf("  Cell chunks       : %lu\n",(unsigned long)cellRx.chunks);
        Serial.printf("  Received packets  : battery=%lu IMU=%lu rejected=%lu ignored=%lu\n",
                      (unsigned long)validPackets,(unsigned long)imuPackets,
                      (unsigned long)rejectedPackets,(unsigned long)ignoredSenders);
        if (haveData) Serial.printf("  Battery age / seq : %lu ms / %lu\n",
                                    (unsigned long)(now-lastDataMs),(unsigned long)lastBatterySequence);
        if (haveImu) Serial.printf("  IMU receive age   : %lu ms\n", (unsigned long)(now-lastImuMs));
        if (haveData || haveImu || cellRx.chunks) Serial.printf("  RSSI / SNR        : %d dBm / %.1f dB\n",lastRssi,lastSnr);
        if (radio.failed()) Serial.printf("  LoRa fault        : %s\n",radio.lastError());
        Serial.println("============================================================\n");
    }
}
