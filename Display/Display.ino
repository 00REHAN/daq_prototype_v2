// Replace only the main sketch in your EXISTING working Waveshare project.
// Keep dashboard.*, waveshare_lcd_port.*, assets, libraries, and board settings.
#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "waveshare_lcd_port.h"
#include "dashboard.h"
#include "Telemetry.h"
#include "ServiceClock.h"
#include <esp_arduino_version.h>

#define DASH_DEMO_MODE 0
constexpr uint32_t UPDATE_MS = 100; // Render cadence; transmitter sends every 333 ms.
constexpr uint32_t TELEMETRY_TIMEOUT_MS = 1000;
constexpr uint8_t ESPNOW_CHANNEL = 1;

struct ReceivedItem {
    TelemetryPacket packet;
    uint32_t receivedAtMs;
};

static Dashboard dashboard;
static DAQData data;
static uint16_t *backgroundBuffer = nullptr;
static uint16_t *frameBuffer = nullptr;
static bool ready = false;
static bool receivedTelemetry = false;
static uint32_t lastTelemetryMs = 0;
static QueueHandle_t telemetryQueue = nullptr;
static ServiceClock serviceClock;
static bool clockReady = false, applicationStarted = false;
static uint32_t bootAt = 0, lastSerialMs = 0;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
#else
void onDataRecv(const uint8_t *info, const uint8_t *incomingData, int len) {
#endif
    (void)info;
    if (!telemetryQueue || !incomingData || len != (int)sizeof(TelemetryPacket)) return;
    ReceivedItem item = {};
    memcpy(&item.packet, incomingData, sizeof(item.packet));
    item.receivedAtMs = millis();
    // ESP-NOW calls this from a Wi-Fi task, not an ISR.
    // Queue length is ONE: discard an older unread sample in favor of the latest.
    xQueueOverwrite(telemetryQueue, &item);
}

bool readTelemetry(DAQData &out) {
    ReceivedItem item;
    if (xQueueReceive(telemetryQueue, &item, 0) != pdTRUE) return false;
    const TelemetryPacket &packet = item.packet;
    if (!telemetryFinite(packet)) return false;
    out.voltage = packet.voltage;
    out.current = packet.current;
    out.soc = packet.soc;
    out.batteryTemperature = packet.temperature;
    out.speed = packet.speed;
    out.rpm = packet.rpm;
    out.power = packet.voltage * packet.current / 1000.0f;
    lastTelemetryMs = item.receivedAtMs;
    receivedTelemetry = true;
    return true;
}

static void present(bool valid) {
    const uint16_t *pixels = dashboard.render(data, valid, false);
    auto lcd = get_lcd();
    if (lcd && pixels) {
        lcd->drawBitmap(0, 0, DASH_WIDTH, DASH_HEIGHT,
                        reinterpret_cast<const uint8_t *>(pixels));
    }
}

void startDisplay() {
    Serial.println("\nTKM WAVESHARE TELEMETRY RECEIVER");

    telemetryQueue = xQueueCreate(1, sizeof(ReceivedItem));
    if (!telemetryQueue) { Serial.println("Telemetry queue allocation failed."); return; }
    if (!WiFi.mode(WIFI_STA)) { Serial.println("Wi-Fi startup failed."); return; }
    WiFi.setSleep(false);
    Serial.print("Waveshare MAC: ");
    Serial.println(WiFi.macAddress());
    esp_err_t channelResult = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (channelResult != ESP_OK) {
        Serial.printf("Channel error: %d\n", (int)channelResult);
        return;
    }
    if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW initialization failed."); return; }
    if (esp_now_register_recv_cb(onDataRecv) != ESP_OK) {
        Serial.println("ESP-NOW receive callback registration failed.");
        return;
    }
    if (!waveshare_lcd_init()) { Serial.println("LCD startup failed."); return; }
    backgroundBuffer = static_cast<uint16_t *>(ps_malloc(DASH_PIXELS * sizeof(uint16_t)));
    frameBuffer = static_cast<uint16_t *>(ps_malloc(DASH_PIXELS * sizeof(uint16_t)));
    if (!backgroundBuffer || !frameBuffer) {
        free(backgroundBuffer);
        free(frameBuffer);
        backgroundBuffer = nullptr;
        frameBuffer = nullptr;
        Serial.println("PSRAM allocation failed.");
        return;
    }
    ready = dashboard.begin(backgroundBuffer, frameBuffer);
    if (!ready) { Serial.println("Dashboard initialization failed."); return; }
    present(false);
    Serial.println("Waiting for ESP-NOW telemetry on channel 1...");
}

void setup() {
    Serial.begin(115200);
    bootAt = millis();
    clockReady = serviceClock.begin();
    if (!clockReady) Serial.println("Display service timer failed; reset S3.");
}

void loop() {
    if (!clockReady) { vTaskSuspend(nullptr); return; }
    serviceClock.waitForTick();
    uint32_t now = millis();
    if (!applicationStarted) {
        if (uint32_t(now - bootAt) < 1000) return;
        startDisplay();
        applicationStarted = true;
        now = millis();
    }
    if (!ready) return;
    readTelemetry(data); // Whole packet copied through a one-item queue.
    now = millis();
    bool valid = receivedTelemetry && uint32_t(now-lastTelemetryMs) <= TELEMETRY_TIMEOUT_MS;
    if (uint32_t(now-lastSerialMs) >= 2000) {
        lastSerialMs = now;
        Serial.printf("\nDISPLAY INPUT: %s\n",valid?"FRESH":"WAITING/STALE");
        if (receivedTelemetry) {
            Serial.printf("  Voltage       : %.2f V\n  Current       : %.2f A\n  SOC           : %.1f %%\n",
                          data.voltage,data.current,data.soc);
            Serial.printf("  Battery temp  : %.1f C\n  Power         : %.3f kW\n  Motor RPM     : %u\n  Speed         : %.2f km/h\n\n",
                          data.batteryTemperature,data.power,unsigned(data.rpm),data.speed);
        }
    }
    static uint32_t lastUpdate = 0;
    if (uint32_t(now-lastUpdate) < UPDATE_MS) return;
    lastUpdate = now;
    present(valid);
}
