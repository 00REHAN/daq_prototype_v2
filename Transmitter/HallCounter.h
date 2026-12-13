#pragma once
#include <stdint.h>
#include <math.h>

constexpr int HALL_HIGH_THRESHOLD = 400;
constexpr int HALL_LOW_THRESHOLD = 350;
static_assert(HALL_LOW_THRESHOLD < HALL_HIGH_THRESHOLD, "Invalid Hall hysteresis");
constexpr uint8_t HALL_CONFIRM_SAMPLES = 2;

// Algorithm only: can be checked independently of the ESP32/ADC driver.
class HallCounter {
public:
    uint32_t pulses = 0;
    // Start unarmed: observe a confirmed low before counting a rising pulse.
    bool high = true;
    uint8_t run = 0;
    void breakRun() { run = 0; }
    void sample(int adc) {
        const bool crossing = high ? adc < HALL_LOW_THRESHOLD : adc > HALL_HIGH_THRESHOLD;
        if (!crossing) { run = 0; return; }
        if (++run < HALL_CONFIRM_SAMPLES) return;
        run = 0;
        high = !high;
        if (high) ++pulses;
    }
};

inline float rpmFromPulses(uint32_t pulses, uint32_t elapsedMs, float pulsesPerRevolution) {
    return elapsedMs && pulsesPerRevolution > 0
        ? float(pulses) * 60000.0f / (pulsesPerRevolution * float(elapsedMs)) : 0.0f;
}
inline uint16_t rpmForPacket(float rpm) {
    if (!isfinite(rpm) || rpm <= 0) return 0;
    return rpm >= 65535.0f ? 65535 : uint16_t(lroundf(rpm));
}

inline float scaledRpm(float rawRpm, float divisor) {
    return isfinite(rawRpm) && rawRpm > 0 && divisor > 0 ? rawRpm / divisor : 0.0f;
}
