#pragma once
#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// Timer callback only signals the Arduino loop task. Application work stays in loop().
// Uses task notification slot 0 on the Arduino loop task.
class ServiceClock {
public:
    bool begin() {
        task_ = xTaskGetCurrentTaskHandle();
        esp_timer_create_args_t config = {};
        config.callback = onTick;
        config.arg = this;
        config.dispatch_method = ESP_TIMER_TASK;
        config.name = "tkm_1ms";
        if (esp_timer_create(&config, &timer_) != ESP_OK) return false;
        if (esp_timer_start_periodic(timer_, 1000) != ESP_OK) {
            esp_timer_delete(timer_);
            timer_ = nullptr;
            return false;
        }
        return true;
    }
    void waitForTick() {
        // Suspend only this task until an event; other tasks and idle can run.
        // Missed ticks coalesce instead of replaying old work in a burst.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
private:
    TaskHandle_t task_ = nullptr;
    esp_timer_handle_t timer_ = nullptr;
    static void onTick(void *arg) {
        // ESP_TIMER_TASK: this is a task callback, not an ISR.
        auto *self = static_cast<ServiceClock *>(arg);
        xTaskNotifyGive(self->task_);
    }
};
