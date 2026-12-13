#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "LoRaPackets.h"
constexpr int MPU_SDA_PIN=21, MPU_SCL_PIN=15;
constexpr uint32_t IMU_FRESHNESS_MS=500;
struct MpuSnapshot {
    bool connected=false, reportsEnabled=false;
    uint8_t receivedMask=0, identity=0, address=0;
    uint32_t events=0, resets=0, errors=0, receivedAt=0;
    ImuPacket packet;
    bool fresh(uint32_t now) const {
        return connected && reportsEnabled && receivedMask==3 && uint32_t(now-receivedAt)<=IMU_FRESHNESS_MS;
    }
};
// Dedicated I2C worker. No sensor library needed; registers follow TDK MPU6050/MPU6500 maps.
class MpuSensor {
public:
    bool begin() {
        esp_timer_create_args_t c={};c.callback=tick;c.arg=this;
        c.dispatch_method=ESP_TIMER_TASK;c.name="mpu_tick";
        if(esp_timer_create(&c,&timer_)!=ESP_OK)return false;
        if(xTaskCreatePinnedToCore(worker,"mpu_i2c",4096,this,1,&task_,1)!=pdPASS) {
            esp_timer_delete(timer_);timer_=nullptr;return false;
        }
        if(esp_timer_start_periodic(timer_,10000)!=ESP_OK) {
            vTaskDelete(task_);task_=nullptr;esp_timer_delete(timer_);timer_=nullptr;return false;
        }
        return true;
    }
    MpuSnapshot snapshot(uint32_t now) {
        portENTER_CRITICAL(&mux_);MpuSnapshot s=shared_;portEXIT_CRITICAL(&mux_);
        for(unsigned i=0;i<3;++i)s.packet.ageMs[i]=uint32_t(now-s.receivedAt);
        return s;
    }
private:
    TwoWire wire_{0};
    TaskHandle_t task_=nullptr;
    esp_timer_handle_t timer_=nullptr;
    portMUX_TYPE mux_=portMUX_INITIALIZER_UNLOCKED;
    MpuSnapshot shared_;
    uint8_t address_=0x68, identity_=0;
    static void tick(void *arg) {xTaskNotifyGive(static_cast<MpuSensor*>(arg)->task_);}
    void publish(const MpuSnapshot &s) {portENTER_CRITICAL(&mux_);shared_=s;portEXIT_CRITICAL(&mux_);}
    bool writeReg(uint8_t reg,uint8_t value) {
        wire_.beginTransmission(address_);wire_.write(reg);wire_.write(value);
        return wire_.endTransmission()==0;
    }
    bool readReg(uint8_t reg,uint8_t *out,uint8_t count) {
        wire_.beginTransmission(address_);wire_.write(reg);
        if(wire_.endTransmission(false)!=0)return false;
        if(wire_.requestFrom(static_cast<uint8_t>(address_),static_cast<size_t>(count),true)!=static_cast<size_t>(count)) {
            while(wire_.available())wire_.read();return false;
        }
        for(unsigned i=0;i<count;++i)out[i]=uint8_t(wire_.read());
        return true;
    }
    bool configure() {
        bool found=false;identity_=0;
        for(uint8_t addr: {uint8_t(0x68),uint8_t(0x69)}) {
            address_=addr;uint8_t id=0;
            if(readReg(0x75,&id,1)&&(id==0x68||id==0x70)) {identity_=id;found=true;break;}
        }
        if(!found)return false;
        // PLL clock, all axes enabled, DLPF ~21 Hz, 100 Hz, +/-500 deg/s, +/-8g.
        bool ok=writeReg(0x6B,0x01)&&writeReg(0x6C,0)&&writeReg(0x1A,0x04)&&
            writeReg(0x19,9)&&writeReg(0x1B,0x08)&&writeReg(0x1C,0x10)&&writeReg(0x38,1);
        if(identity_==0x70)ok=ok&&writeReg(0x1D,0x04);
        return ok;
    }
    static int16_t be16(const uint8_t *p) {return int16_t((uint16_t(p[0])<<8)|p[1]);}
    static void worker(void *arg) {
        auto *self=static_cast<MpuSensor*>(arg);
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        MpuSnapshot s;
        bool bus=self->wire_.begin(MPU_SDA_PIN,MPU_SCL_PIN,100000);
        self->wire_.setTimeOut(10);
        uint32_t retry=millis()-2000, settle=0;
        uint64_t previous=0;
        unsigned samples=0, failures=0;
        float sum[3]={},square[3]={},bias[3]={};
        for(;;) {
            ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
            uint32_t now=millis();
            if(!s.connected) {
                if(uint32_t(now-retry)<2000)continue;
                retry=now;
                if(!bus)bus=self->wire_.begin(MPU_SDA_PIN,MPU_SCL_PIN,100000);
                s.connected=bus&&self->configure();s.reportsEnabled=false;s.receivedMask=0;
                s.identity=self->identity_;s.address=self->address_;
                if(s.connected) {
                    ++s.resets;settle=now;samples=0;previous=0;failures=0;
                    for(unsigned i=0;i<3;++i) {sum[i]=square[i]=bias[i]=0;s.packet.values[i+3]=0;}
                }
                self->publish(s);continue;
            }
            if(uint32_t(now-settle)<200)continue;
            uint8_t status=0,raw[14];
            bool ok=self->readReg(0x3A,&status,1);
            if(ok && !(status&1)) {
                if(uint32_t(now-settle)>1000 && uint32_t(now-s.receivedAt)>1000) {
                    s.connected=false;s.reportsEnabled=false;s.receivedMask=0;self->publish(s);
                }
                continue;
            }
            if(!ok||!self->readReg(0x3B,raw,14)) {
                ++s.errors;
                if(++failures>=3) {s.connected=false;s.reportsEnabled=false;s.receivedMask=0;}
                self->publish(s);continue;
            }
            failures=0;
            float a[3],g[3];
            for(unsigned i=0;i<3;++i) {a[i]=be16(raw+2*i)/4096.0f;g[i]=be16(raw+8+2*i)/65.5f;}
            ++s.events;s.receivedAt=now;
            uint64_t us=esp_timer_get_time();
            if(!s.reportsEnabled) {
                float norm=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
                bool still=fabsf(norm-1.0f)<0.12f;
                for(float v:g)still=still&&fabsf(v)<5.0f;
                if(!still) {samples=0;for(unsigned i=0;i<3;++i)sum[i]=square[i]=0;}
                else {
                    for(unsigned i=0;i<3;++i) {sum[i]+=g[i];square[i]+=g[i]*g[i];}
                    if(++samples>=300) {
                        bool stable=true;
                        for(unsigned i=0;i<3;++i) {
                            bias[i]=sum[i]/samples;
                            stable=stable&&(square[i]/samples-bias[i]*bias[i]<0.25f);
                        }
                        s.reportsEnabled=stable;
                        samples=0;for(unsigned i=0;i<3;++i)sum[i]=square[i]=0;
                    }
                }
                previous=us;self->publish(s);continue;
            }
            float dt=previous?float(us-previous)/1000000.0f:0;previous=us;
            // A long sampling gap loses rotation information: recalibrate instead of hiding it.
            if(dt>0.1f) {
                s.reportsEnabled=false;s.receivedMask=0;samples=0;
                for(unsigned i=0;i<3;++i){sum[i]=square[i]=0;s.packet.values[i+3]=0;}
                self->publish(s);continue;
            }
            for(unsigned i=0;i<3;++i) {
                s.packet.values[i]=a[i];
                s.packet.values[i+3]+=(g[i]-bias[i])*dt;
            }
            ++s.packet.sequence;s.receivedMask=3;self->publish(s);
        }
    }
};
