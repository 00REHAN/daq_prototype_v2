#pragma once
#include <Arduino.h>
#include "Telemetry.h"
#include "LoRaPackets.h"
#include "CellPackets.h"

inline void printBatteryDrive(const TelemetryPacket &p, bool available, bool fresh) {
    Serial.printf("\nBATTERY / DRIVE     %s\n", !available ? "WAITING FOR DATA" : fresh ? "FRESH" : "STALE CACHE");
    if (!available) return;
    Serial.printf("  Voltage           : %8.2f V\n", p.voltage);
    Serial.printf("  Current           : %8.2f A\n", p.current);
    Serial.printf("  State of charge   : %8.1f %%\n", p.soc);
    Serial.printf("  Battery temp      : %8.1f C\n", p.temperature);
    Serial.printf("  Power             : %8.3f kW\n", p.voltage * p.current / 1000.0f);
    Serial.printf("  Motor RPM         : %8u rpm\n", unsigned(p.rpm));
    Serial.printf("  Calculated speed  : %8.2f km/h\n", p.speed);
}

inline void printImuView(const ImuPacket &p, bool available, bool fresh) {
    Serial.printf("\nMPU6050/6500             %s\n", !available ? "WAITING / CALIBRATING" : fresh ? "FRESH" : "STALE CACHE");
    if (!available) return;
    const float *v=p.values;
    Serial.printf("  G-force (gravity included): X=% .4f  Y=% .4f  Z=% .4f g\n",v[0],v[1],v[2]);
    Serial.printf("  Integrated gyro angles   : X=% .3f  Y=% .3f  Z=% .3f deg\n",v[3],v[4],v[5]);
    Serial.println("  Angles are relative axis integrals; drift is expected.");
}

inline void printCellView(const CellSnapshot &p,uint32_t now) {
    Serial.printf("\nINDIVIDUAL CELLS    %s\n",!p.valid?"WAITING FOR COMPLETE SET":p.fresh(now)?"FRESH":"STALE CACHE");
    if (!p.valid) return;
    float sum=0,minV=1e9f,maxV=0;
    for (unsigned i=0;i<p.count;++i) {
        float volts=p.raw[i]*CELL_RAW_TO_VOLTS;
        sum+=volts;if(volts<minV)minV=volts;if(volts>maxV)maxV=volts;
        Serial.printf("  Cell %02u           : %7.3f V\n",i+1,volts);
    }
    Serial.printf("  Cell sum          : %7.3f V\n",sum);
    Serial.printf("  Cell spread       : %7.3f V\n",maxV-minV);
    Serial.printf("  Count / age       : %u / %lu ms\n",unsigned(p.count),(unsigned long)(now-p.capturedAtMs));
}
