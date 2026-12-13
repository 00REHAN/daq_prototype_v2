#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>
#include <esp_timer.h>
#include <freertos/task.h>
#include "Telemetry.h"
#include "CellPackets.h"
constexpr int SD_CS_PIN = 10;
constexpr int SD_SCK_PIN = 12, SD_MISO_PIN = 13, SD_MOSI_PIN = 11;
constexpr uint32_t SD_LOG_INTERVAL_MS = 333;
struct LogRecord {
    uint64_t timestampUs=0;
    uint32_t ms=0, bmsAge=0, cellAge=0;
    bool bmsValid=false, bmsFresh=false, hallValid=false, imuFresh=false;
    uint8_t imuMask=0;
    TelemetryPacket battery={};
    float imu[6]={};
    uint32_t imuAge[3]={};
    CellSnapshot cells;
};
// Only the dedicated SD worker calls beginOnBus() and service().
// Arduino loop only submits value copies to a bounded queue (zero wait).
class SdLogger {
public:
    bool prepare() { queue_=xQueueCreate(32,sizeof(LogRecord)); return queue_!=nullptr; }
    bool begin() {
        if (!prepare()) {state_=3;return false;}
        esp_timer_create_args_t c={};c.callback=tick;c.arg=this;
        c.dispatch_method=ESP_TIMER_TASK;c.name="sd_poll";
        if(esp_timer_create(&c,&timer_)!=ESP_OK) {state_=3;return false;}
        if(xTaskCreatePinnedToCore(worker,"sd_log",8192,this,1,&task_,1)!=pdPASS) {
            esp_timer_delete(timer_);timer_=nullptr;state_=3;return false;
        }
        if(esp_timer_start_periodic(timer_,10000)!=ESP_OK) {
            // Worker has not touched the filesystem until its first notification.
            vTaskDelete(task_);task_=nullptr;esp_timer_delete(timer_);timer_=nullptr;
            state_=3;return false;
        }
        return true;
    }
    void submit(const LogRecord &r) {
        if (!queue_ || xQueueSend(queue_,&r,0)!=pdTRUE) ++dropped_;
    }
    void beginOnBus() {
        if (!queue_) {state_=3;return;}
        if (!SD.begin(SD_CS_PIN,spi_,1000000)) {state_=3;return;}
        if (SD.cardType()==CARD_NONE) {state_=3;return;}
        for (unsigned n=1;n<=99999;++n) {
            snprintf(path_,sizeof(path_),"/TKM_%05u.csv",n);
            if (SD.exists(path_)) continue;
            file_=SD.open(path_,FILE_WRITE);
            if (!file_) {state_=3;return;}
            String header="Serial_Number,Timestamp,Speed_kmh,RPM,Voltage_V,Current_A,Power_W,State_of_Charge_pct,Battery_Temperature_C,Cell_Series_1_V,Cell_Series_2_V,Cell_Series_3_V,Cell_Series_4_V,Cell_Series_5_V,Cell_Series_6_V,Cell_Series_7_V,Cell_Series_8_V,Cell_Series_9_V,Cell_Series_10_V,Cell_Series_11_V,Cell_Series_12_V,Cell_Series_13_V,Cell_Series_14_V,G_Force_X_g,G_Force_Y_g,G_Force_Z_g,Gyro_Angle_X_deg,Gyro_Angle_Y_deg,Gyro_Angle_Z_deg";
            header+='\n';
            if (file_.print(header)!=header.length()) {fail();return;}
            file_.flush();lastFlush_=millis();state_=1;return;
        }
        state_=3;
    }
    void service() {
        if (!queue_) return;
        LogRecord r;
        if (state_!=1) {
            while (xQueueReceive(queue_,&r,0)==pdTRUE) ++dropped_;
            return;
        }
        // One row per worker wake; main loop enqueues without waiting.
        if (xQueueReceive(queue_,&r,0)==pdTRUE) {
            String s; s.reserve(1024);
            auto num=[&](double v,unsigned dp) {s+=',';s+=String(v,dp);};
            auto blank=[&]() {s+=',';};
            s+=String(written_.load()+1);
            num(double(r.timestampUs)/1000000.0,3);
            if(r.hallValid) {num(r.battery.speed,3);num(r.battery.rpm,0);}else {blank();blank();}
            const float b[]={r.battery.voltage,r.battery.current,r.battery.voltage*r.battery.current,r.battery.soc,r.battery.temperature};
            for(float v:b) {if(r.bmsFresh) num(v,3);else blank();}
            for(unsigned i=0;i<14;++i) {
                if(r.cells.fresh(r.ms)&&i<r.cells.count)num(r.cells.raw[i]*CELL_RAW_TO_VOLTS,3);else blank();
            }
            for(unsigned i=0;i<6;++i) {if(r.imuFresh)num(r.imu[i],5);else blank();}
            s+='\n';
            if(file_.print(s)!=s.length()) {++dropped_;fail();return;}
            ++written_;
        }
        if(uint32_t(millis()-lastFlush_)>=1000) {file_.flush();lastFlush_=millis();}
        if(stop_.load() && uxQueueMessagesWaiting(queue_)==0) {
            file_.flush();file_.close();state_=2;
        }
    }
    void requestStop() {stop_=true;}
    void printStatus() const {
        unsigned state=state_.load();
        Serial.printf("\nSD LOGGING\n  State             : %s\n",state==0?"INITIALIZING":state==1?"LOGGING":state==2?"STOPPED / SAFE TO REMOVE":"FAILED / RESET TO RETRY");
        if(state==1||state==2) Serial.printf("  File              : %s\n",path_);
        Serial.printf("  Rows / dropped    : %lu / %lu\n  Write errors      : %lu\n  Interval          : 333 ms; send 's' to stop\n",(unsigned long)written_.load(),(unsigned long)dropped_.load(),(unsigned long)errors_.load());
    }
private:
    SPIClass spi_{FSPI}; // Dedicated SPI2 on ESP32-S3.
    TaskHandle_t task_=nullptr;
    esp_timer_handle_t timer_=nullptr;
    static void tick(void *arg) {xTaskNotifyGive(static_cast<SdLogger*>(arg)->task_);}
    static void worker(void *arg) {
        auto *self=static_cast<SdLogger*>(arg);
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        pinMode(SD_CS_PIN,OUTPUT);digitalWrite(SD_CS_PIN,HIGH);
        self->spi_.begin(SD_SCK_PIN,SD_MISO_PIN,SD_MOSI_PIN,SD_CS_PIN);
        self->beginOnBus();
        for(;;) {self->service();ulTaskNotifyTake(pdTRUE,portMAX_DELAY);}
    }
    QueueHandle_t queue_=nullptr;
    File file_;
    char path_[24]={};
    uint32_t lastFlush_=0;
    std::atomic<unsigned> state_{0};
    std::atomic<uint32_t> written_{0},dropped_{0},errors_{0};
    std::atomic<bool> stop_{false};
    void fail() {++errors_;file_.close();state_=3;}
};
