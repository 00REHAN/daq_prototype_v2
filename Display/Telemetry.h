#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>

// Must match the user's Waveshare sketch exactly. Do NOT pack this struct.
struct TelemetryPacket {
    float voltage;
    float current;
    float soc;
    float temperature;
    float speed;
    uint16_t rpm;
};
static_assert(sizeof(float) == 4, "Requires 32-bit floats");
static_assert(sizeof(TelemetryPacket) == 24, "Display expects 24 bytes, including padding");
static_assert(offsetof(TelemetryPacket, rpm) == 20, "Unexpected packet layout");

inline bool telemetryFinite(const TelemetryPacket &p) {
    return isfinite(p.voltage) && isfinite(p.current) && isfinite(p.soc) &&
           isfinite(p.temperature) && isfinite(p.speed);
}

inline int encodePayload(char *out, size_t capacity, uint32_t seq,
                         const TelemetryPacket &p) {
    return snprintf(out, capacity, "TKM1,%lu,%.2f,%.2f,%.1f,%.1f,%.1f,%u",
                    (unsigned long)seq, p.voltage, p.current, p.soc,
                    p.temperature, p.speed, (unsigned)p.rpm);
}

// Read an unsigned decimal followed by a comma, rejecting signs and overflow.
inline bool readUnsigned(const char *&cursor, unsigned long maximum,
                         unsigned long &value) {
    if (*cursor < '0' || *cursor > '9') return false;
    char *end = nullptr;
    errno = 0;
    value = strtoul(cursor, &end, 10);
    if (errno == ERANGE || value > maximum || *end != ',') return false;
    cursor = end + 1;
    return true;
}

inline bool decodePayload(const char *payload, uint32_t &seq,
                          TelemetryPacket &packet) {
    if (strncmp(payload, "TKM1,", 5) != 0) return false;
    const char *cursor = payload + 5;
    unsigned long sequence = 0;
    if (!readUnsigned(cursor, UINT32_MAX, sequence)) return false;
    TelemetryPacket p = {};
    int consumed = 0;
    if (sscanf(cursor, "%f,%f,%f,%f,%f,%n", &p.voltage, &p.current, &p.soc,
               &p.temperature, &p.speed, &consumed) != 5 || consumed <= 0)
        return false;
    cursor += consumed;
    if (*cursor < '0' || *cursor > '9') return false;
    char *end = nullptr;
    errno = 0;
    unsigned long rpm = strtoul(cursor, &end, 10);
    if (errno == ERANGE || *end != '\0' || rpm > UINT16_MAX) return false;
    p.rpm = (uint16_t)rpm;
    if (!telemetryFinite(p)) return false;
    seq = (uint32_t)sequence;
    packet = p;
    return true;
}

// +RCV contains commas inside Data: use Length to locate the RSSI/SNR suffix.
inline bool decodeRcv(const char *line, uint16_t &sender, uint32_t &seq,
                      TelemetryPacket &packet, int &rssi, float &snr) {
    if (strncmp(line, "+RCV=", 5) != 0) return false;
    const char *cursor = line + 5;
    unsigned long address = 0, length = 0;
    if (!readUnsigned(cursor, UINT16_MAX, address) ||
        !readUnsigned(cursor, 240, length) || length == 0) return false;
    if (strlen(cursor) <= length || cursor[length] != ',') return false;
    char payload[241];
    memcpy(payload, cursor, length);
    payload[length] = '\0';
    int consumed = 0;
    if (sscanf(cursor + length + 1, "%d,%f%n", &rssi, &snr, &consumed) != 2 ||
        consumed <= 0 || cursor[length + 1 + consumed] != '\0' || !isfinite(snr))
        return false;
    if (!decodePayload(payload, seq, packet)) return false;
    sender = (uint16_t)address;
    return true;
}
