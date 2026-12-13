#pragma once
#include "Telemetry.h"

constexpr unsigned MAX_BMS_CELLS = 30; // Documented detail frames10..19, three cells each.
constexpr unsigned CELLS_PER_LORA_CHUNK = 10;
constexpr uint32_t CELL_FRESHNESS_MS = 6000;
// PDF gives byte layout but does not explicitly label cell-voltage units.
// Millivolt interpretation is configurable; verify cell sum against pack voltage.
constexpr float CELL_RAW_TO_VOLTS = 0.001f;

struct CellSnapshot {
    bool valid = false;
    uint8_t source = 0, count = 0;
    uint32_t sequence = 0, capturedAtMs = 0;
    uint16_t raw[MAX_BMS_CELLS] = {};
    bool fresh(uint32_t now) const { return valid && uint32_t(now-capturedAtMs) <= CELL_FRESHNESS_MS; }
};
struct CellChunk {
    uint32_t sequence = 0, ageMs = 0;
    uint8_t source = 0, total = 0, start = 0, count = 0;
    uint16_t raw[CELLS_PER_LORA_CHUNK] = {};
};
inline bool cellChunkValid(const CellChunk &p) {
    return p.total > 0 && p.total <= MAX_BMS_CELLS && p.count > 0 &&
           p.count <= CELLS_PER_LORA_CHUNK && unsigned(p.start)+p.count <= p.total;
}
inline int encodeCells(char *out,size_t cap,const CellChunk &p) {
    if (!cellChunkValid(p)) return -1;
    int used=snprintf(out,cap,"CELL1,%lu,%u,%u,%u,%u,%lu",
        (unsigned long)p.sequence,unsigned(p.source),unsigned(p.total),unsigned(p.start),
        unsigned(p.count),(unsigned long)p.ageMs);
    if (used<=0 || used>=int(cap)) return -1;
    for (unsigned i=0;i<p.count;++i) {
        int n=snprintf(out+used,cap-size_t(used),",%u",unsigned(p.raw[i]));
        if (n<=0 || n>=int(cap)-used) return -1;
        used+=n;
    }
    return used;
}
inline bool decodeCells(const char *text,CellChunk &out) {
    if (strncmp(text,"CELL1,",6)!=0) return false;
    const char *cursor=text+6; unsigned long n; CellChunk p;
    if (!readUnsigned(cursor,UINT32_MAX,n)) return false;
    p.sequence=uint32_t(n);
    if (!readUnsigned(cursor,255,n)) return false;
    p.source=uint8_t(n);
    if (!readUnsigned(cursor,MAX_BMS_CELLS,n)) return false;
    p.total=uint8_t(n);
    if (!readUnsigned(cursor,MAX_BMS_CELLS,n)) return false;
    p.start=uint8_t(n);
    if (!readUnsigned(cursor,CELLS_PER_LORA_CHUNK,n)) return false;
    p.count=uint8_t(n);
    if (!readUnsigned(cursor,UINT32_MAX,n)) return false;
    p.ageMs=uint32_t(n);
    if (!cellChunkValid(p)) return false;
    for (unsigned i=0;i<p.count;++i) {
        if (i+1<p.count) {
            if (!readUnsigned(cursor,UINT16_MAX,n)) return false;
        } else {
            if (*cursor<'0'||*cursor>'9') return false;
            char *end=nullptr; errno=0; n=strtoul(cursor,&end,10);
            if (errno==ERANGE||n>UINT16_MAX||*end!='\0') return false;
        }
        p.raw[i]=uint16_t(n);
    }
    out=p; return true;
}

class CellRx {
public:
    CellSnapshot complete;
    uint32_t chunks = 0;
    bool accept(const CellChunk &p,uint32_t now) {
        if (!cellChunkValid(p)||p.ageMs>CELL_FRESHNESS_MS) return false;
        if (complete.valid && p.source==complete.source && p.sequence==complete.sequence) {
            ++chunks; return true; // Duplicate must not refresh measurement age.
        }
        if (active_ && p.source==pending_.source && p.sequence!=pending_.sequence &&
            int32_t(p.sequence-pending_.sequence)<=0) return false;
        if (!active_||p.source!=pending_.source||p.sequence!=pending_.sequence) {
            pending_=CellSnapshot();pending_.source=p.source;pending_.count=p.total;
            pending_.sequence=p.sequence;pending_.capturedAtMs=now-p.ageMs;
            mask_=0;active_=true;
        }
        if (p.total!=pending_.count) return false;
        for (unsigned i=0;i<p.count;++i) {
            unsigned index=p.start+i;
            if ((mask_&(uint32_t(1)<<index)) && pending_.raw[index]!=p.raw[i]) return false;
        }
        for (unsigned i=0;i<p.count;++i) {
            unsigned index=p.start+i;pending_.raw[index]=p.raw[i];mask_|=uint32_t(1)<<index;
        }
        ++chunks;
        if (mask_==((uint32_t(1)<<pending_.count)-1)) {
            pending_.valid=true;complete=pending_; // Only publish a complete single-sequence set.
        }
        return true;
    }
private:
    bool active_ = false;
    uint32_t mask_ = 0;
    CellSnapshot pending_;
};
