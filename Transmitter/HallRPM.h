#pragma once
#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "HallCounter.h"

constexpr int HALL_PIN = 6; // GPIO6 is ADC1 on the ESP32-S3.
constexpr float HALL_PULSES_PER_REVOLUTION = 5.0f; // Verify actual pulses/shaft revolution.
constexpr float RPM_OUTPUT_DIVISOR = 1.0f; // No extra division; pulses/revolution already divides by 5.
static_assert(RPM_OUTPUT_DIVISOR > 0, "RPM divisor must be positive");
constexpr uint32_t HALL_SAMPLE_US = 200; // Target 5 kHz, not a guaranteed sampling rate.
constexpr uint32_t RPM_WINDOW_MS = 1000;

// Separate task: CAN draining, radio processing and Serial logging do not directly
// hold up analogRead(). Timer callbacks only notify; ADC work is in the task.
class HallRPM {
public:
    bool begin(uint32_t now) {
        analogReadResolution(12);
        analogSetPinAttenuation(HALL_PIN, ADC_11db);
        baselineMs_ = now;
        if (xTaskCreatePinnedToCore(sampleTask, "hall_adc", 4096, this, 2, &task_, 0) != pdPASS)
            return false;
        esp_timer_create_args_t c = {};
        c.callback = tick;
        c.arg = this;
        c.dispatch_method = ESP_TIMER_TASK;
        c.name = "hall_sample";
        esp_err_t err = esp_timer_create(&c, &timer_);
        if (err == ESP_OK) err = esp_timer_start_periodic(timer_, HALL_SAMPLE_US);
        if (err != ESP_OK) {
            if (timer_) { esp_timer_delete(timer_); timer_ = nullptr; }
            vTaskDelete(task_);
            task_ = nullptr;
            return false;
        }
        return true;
    }
    bool update(uint32_t now) {
        const uint32_t elapsed = uint32_t(now - baselineMs_);
        if (elapsed < RPM_WINDOW_MS) return false;
        uint32_t total;
        portENTER_CRITICAL(&mux_);
        total = counter_.pulses;
        lastAdc_ = sampledAdc_;
        minAdc_ = sampledMin_;
        maxAdc_ = sampledMax_;
        sampledMin_ = 4095;
        sampledMax_ = 0;
        gapCount_ = samplingGaps_;
        portEXIT_CRITICAL(&mux_);
        lastPulses_ = total - baselinePulses_;
        rawRpm_ = rpmFromPulses(lastPulses_, elapsed, HALL_PULSES_PER_REVOLUTION);
        rpm_ = scaledRpm(rawRpm_, RPM_OUTPUT_DIVISOR);
        baselinePulses_ = total;
        baselineMs_ = now;
        windowMs_ = elapsed;
        return true;
    }
    uint16_t packetRpm() const { return rpmForPacket(rpm_); }
    float rpm() const { return rpm_; }
    float rawRpm() const { return rawRpm_; }
    int adc() const { return lastAdc_; }
    int minAdc() const { return minAdc_; }
    int maxAdc() const { return maxAdc_; }
    uint32_t windowMs() const { return windowMs_; }
    uint32_t windowPulses() const { return lastPulses_; }
    uint32_t gaps() const { return gapCount_; }
private:
    TaskHandle_t task_ = nullptr;
    esp_timer_handle_t timer_ = nullptr;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    HallCounter counter_;
    int sampledAdc_ = 0, lastAdc_ = 0;
    int sampledMin_ = 4095, sampledMax_ = 0, minAdc_ = 0, maxAdc_ = 0;
    uint32_t windowMs_ = 0;
    uint32_t samplingGaps_ = 0, gapCount_ = 0;
    uint32_t baselinePulses_ = 0, baselineMs_ = 0, lastPulses_ = 0;
    float rpm_ = 0, rawRpm_ = 0;
    static void tick(void *arg) {
        auto *self = static_cast<HallRPM *>(arg);
        xTaskNotifyGive(self->task_);
    }
    static void sampleTask(void *arg) {
        auto *self = static_cast<HallRPM *>(arg);
        int64_t previous = 0;
        for (;;) {
            uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            int64_t now = esp_timer_get_time();
            int value = analogRead(HALL_PIN);
            portENTER_CRITICAL(&self->mux_);
            // Never replay ADC reads as if they were samples from missed ticks.
            if (ticks > 1 || (previous && now - previous > 2 * HALL_SAMPLE_US)) {
                ++self->samplingGaps_;
                self->counter_.breakRun();
            }
            self->sampledAdc_ = value;
            if (value < self->sampledMin_) self->sampledMin_ = value;
            if (value > self->sampledMax_) self->sampledMax_ = value;
            self->counter_.sample(value);
            portEXIT_CRITICAL(&self->mux_);
            previous = now;
        }
    }
};
