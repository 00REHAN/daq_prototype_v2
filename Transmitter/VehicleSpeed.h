#pragma once
#include <math.h>

constexpr float WHEEL_RADIUS_METRES = 5.5f * 0.0254f;
// Motor shaft revolutions per wheel revolution: 1.59:1 reduction.
constexpr float MOTOR_TO_WHEEL_RATIO = 1.59f;
constexpr float SPEED_KMH_PER_MOTOR_RPM =
    2.0f * 3.14159265358979323846f * WHEEL_RADIUS_METRES * 60.0f /
    (MOTOR_TO_WHEEL_RATIO * 1000.0f);
static_assert(WHEEL_RADIUS_METRES > 0 && MOTOR_TO_WHEEL_RATIO > 0, "Invalid drivetrain geometry");

// Input is the corrected motor RPM already in telemetry.rpm; no extra /5 here.
inline float motorRpmToSpeedKmh(float motorRpm) {
    return isfinite(motorRpm) && motorRpm > 0
        ? motorRpm * SPEED_KMH_PER_MOTOR_RPM : 0.0f;
}
