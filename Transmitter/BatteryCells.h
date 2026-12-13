#pragma once
#include "CellPackets.h"

constexpr uint32_t CELL_QUERY_MS = 3000;
constexpr uint32_t CELL_REPLY_TIMEOUT_MS = 1500;

class BatteryCells {
public:
    CellSnapshot latest;
    bool addressKnown=false,pending=false;
    uint8_t source=0,cellCount=0;
    uint32_t queryAt=0,lastHeartbeat=0,receivedGroups=0,queryTimeouts=0;
    bool accepts(uint8_t sa,const uint8_t *d,uint32_t now) {
        if (!addressKnown) {
            if (d[0]!=0&&d[0]!=1) return false;
            source=sa;addressKnown=true;
        }
        if (sa!=source) return false;
        if (d[0]==0||d[0]==1) lastHeartbeat=now;
        return true;
    }
    void observe(const uint8_t *d,uint32_t now) {
        if (d[0]==1) {
            uint8_t n=d[4];
            if (n==0||n>MAX_BMS_CELLS) {cellCount=0;latest.valid=false;pending=false;return;}
            if (n!=cellCount) {cellCount=n;latest.valid=false;pending=false;mask_=0;}
            return;
        }
        if (!pending||d[0]<10||d[0]>19) return;
        if (uint32_t(now-queryAt)>CELL_REPLY_TIMEOUT_MS) {pending=false;++queryTimeouts;return;}
        unsigned group=d[0]-10,start=group*3;
        if (start>=cellCount) return;
        for (unsigned i=0;i<3 && start+i<cellCount;++i)
            collecting_[start+i]=(uint16_t(d[1+i*2])<<8)|d[2+i*2];
        mask_|=uint16_t(1u<<group);++receivedGroups;
        unsigned groups=(cellCount+2)/3;
        if (mask_==((1u<<groups)-1)) {
            latest.valid=true;latest.source=source;latest.count=cellCount;
            latest.capturedAtMs=queryAt; // Conservatively age from query, not final reply.
            ++latest.sequence;
            memcpy(latest.raw,collecting_,sizeof(collecting_));pending=false;
        }
    }
    bool canQuery(uint32_t now) const {
        return addressKnown && cellCount>0 && uint32_t(now-lastHeartbeat)<=5000 && !pending;
    }
    uint32_t requestId() const {return 0x18FF0000UL|(uint32_t(source)<<8)|0xFFUL;}
    void startQuery(uint32_t now) {pending=true;queryAt=now;mask_=0;memset(collecting_,0,sizeof(collecting_));}
    void poll(uint32_t now) {
        if (pending&&uint32_t(now-queryAt)>CELL_REPLY_TIMEOUT_MS) {pending=false;++queryTimeouts;}
    }
private:
    uint16_t mask_=0;
    uint16_t collecting_[MAX_BMS_CELLS]={};
};

class CellSender {
public:
    bool active=false;
    uint32_t completedSequence=0;
    CellSnapshot sending;
    unsigned next=0;
    bool prepare(const CellSnapshot &latest,uint32_t now) {
        if (active&&!sending.fresh(now)) active=false;
        if (!active&&latest.fresh(now)&&latest.sequence!=completedSequence) {
            sending=latest;next=0;active=true;
        }
        return active;
    }
    CellChunk chunk(uint32_t now) const {
        CellChunk p;p.sequence=sending.sequence;p.source=sending.source;p.total=sending.count;
        p.start=uint8_t(next);p.count=uint8_t((sending.count-next)>CELLS_PER_LORA_CHUNK?
            CELLS_PER_LORA_CHUNK:(sending.count-next));p.ageMs=uint32_t(now-sending.capturedAtMs);
        for (unsigned i=0;i<p.count;++i) p.raw[i]=sending.raw[next+i];
        return p;
    }
    void queued() {
        next+=CELLS_PER_LORA_CHUNK;
        if (next>=sending.count) {completedSequence=sending.sequence;active=false;}
    }
};
