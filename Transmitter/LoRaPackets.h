#pragma once
#include "Telemetry.h"

// MPU6050: acceleration X/Y/Z (g, includes gravity), integrated gyro X/Y/Z (deg).
struct ImuPacket {
    uint32_t sequence = 0;
    float values[6] = {};
    uint32_t ageMs[3] = {}; // Host receive age of rotation, acceleration, gyro.
};

inline int encodeImu(char *out, size_t cap, const ImuPacket &p) {
    for (float v : p.values) if (!isfinite(v)) return -1;
    return snprintf(out, cap,
        "IMU2,%lu,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%lu,%lu,%lu",
        (unsigned long)p.sequence, p.values[0], p.values[1], p.values[2],
        p.values[3], p.values[4], p.values[5],
        (unsigned long)p.ageMs[0], (unsigned long)p.ageMs[1], (unsigned long)p.ageMs[2]);
}
inline bool decodeImu(const char *text, ImuPacket &out) {
    if (strncmp(text, "IMU2,", 5) != 0) return false;
    const char *cursor = text + 5;
    unsigned long n;
    ImuPacket p;
    if (!readUnsigned(cursor, UINT32_MAX, n)) return false;
    p.sequence = uint32_t(n);
    for (float &value : p.values) {
        char *end = nullptr;
        errno = 0;
        value = strtof(cursor, &end);
        if (end == cursor || errno == ERANGE || !isfinite(value) || *end != ',') return false;
        cursor = end + 1;
    }
    for (unsigned i = 0; i < 2; ++i) {
        if (!readUnsigned(cursor, UINT32_MAX, n)) return false;
        p.ageMs[i] = uint32_t(n);
    }
    if (*cursor < '0' || *cursor > '9') return false;
    char *end = nullptr;
    errno = 0;
    n = strtoul(cursor, &end, 10);
    if (errno == ERANGE || n > UINT32_MAX || *end != '\0') return false;
    p.ageMs[2] = uint32_t(n);
    out = p;
    return true;
}

inline int encodeCombined(char *out, size_t cap, uint32_t seq,
                          const TelemetryPacket &battery, const ImuPacket &imu) {
    char a[120], b[241];
    int na = encodePayload(a, sizeof(a), seq, battery);
    int nb = encodeImu(b, sizeof(b), imu);
    if (na <= 0 || na >= int(sizeof(a)) || nb <= 0 || nb >= int(sizeof(b))) return -1;
    return snprintf(out, cap, "TKM3|%s|%s", a, b);
}

inline bool decodeRadioPayload(const char *text, bool &hasBattery, bool &hasImu,
                               uint32_t &seq, TelemetryPacket &battery, ImuPacket &imu) {
    hasBattery = hasImu = false;
    if (strncmp(text, "TKM1,", 5) == 0) {
        hasBattery = decodePayload(text, seq, battery);
        return hasBattery;
    }
    if (strncmp(text, "IMU2,", 5) == 0) {
        hasImu = decodeImu(text, imu);
        return hasImu;
    }
    if (strncmp(text, "TKM3|", 5) != 0) return false;
    const char *a = text + 5;
    const char *split = strchr(a, '|');
    if (!split || strchr(split + 1, '|')) return false;
    size_t n = size_t(split - a);
    if (n == 0 || n >= 120) return false;
    char base[120];
    memcpy(base, a, n); base[n] = '\0';
    TelemetryPacket bp = {}; ImuPacket ip; uint32_t bs;
    if (!decodePayload(base, bs, bp) || !decodeImu(split + 1, ip)) return false;
    battery = bp; imu = ip; seq = bs;
    hasBattery = hasImu = true;
    return true;
}

inline bool decodeRadioEnvelope(const char *line, uint16_t &sender,
                                char *payload, size_t capacity, int &rssi, float &snr) {
    if (strncmp(line, "+RCV=", 5) != 0) return false;
    const char *cursor = line + 5;
    unsigned long address, length;
    if (!readUnsigned(cursor, UINT16_MAX, address) ||
        !readUnsigned(cursor, 240, length) || !length || length >= capacity) return false;
    if (strlen(cursor) <= length || cursor[length] != ',') return false;
    int used = 0;
    if (sscanf(cursor + length + 1, "%d,%f%n", &rssi, &snr, &used) != 2 || used <= 0 ||
        cursor[length + 1 + used] != '\0' || !isfinite(snr)) return false;
    memcpy(payload, cursor, length); payload[length] = '\0';
    sender = uint16_t(address);
    return true;
}
