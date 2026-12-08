// Servo angle / pulse maths of the original ServoSystem::_writeAngle/_applyAngle and PCA9685::usToTicks.
#pragma once
#include <stdint.h>

#include "Calibration.h"

namespace servo {

// deg x10 -> pulse (us), clamped to the servo's mechanical limits first (as _writeAngle did).
inline uint16_t degToUs(const cal::ServoCalib &c, uint16_t deg10, bool useLimits = true) {
    if (useLimits) {
        if (deg10 < c.minDeg10) deg10 = c.minDeg10;
        if (deg10 > c.maxDeg10) deg10 = c.maxDeg10;
    }
    if (deg10 > 1800) deg10 = 1800;
    // integer truncation like the original (minPulse + (max - min) * angle / 180) -> same pulse for whole degrees
    return (uint16_t)(c.minUs + ((uint32_t)(c.maxUs - c.minUs) * deg10) / 1800u);
}

// PCA9685 ticks for a pulse at the configured prescale (PCA9685::usToTicks).
inline uint8_t prescaleFor(float oscHz, float freqHz) {
    if (freqHz < 24.0f) freqHz = 24.0f;
    if (freqHz > 1526.0f) freqHz = 1526.0f;
    float p = (oscHz / (4096.0f * freqHz)) + 0.5f - 1.0f;
    if (p < 3.0f) p = 3.0f;
    if (p > 255.0f) p = 255.0f;
    return (uint8_t)p;
}

inline uint16_t usToTicks(uint16_t us, uint32_t oscHz, uint8_t prescale) {
    const uint64_t num = (uint64_t)us * (uint64_t)oscHz;
    const uint64_t den = 1000000ULL * ((uint64_t)prescale + 1ULL);
    uint32_t ticks = (uint32_t)((num + den / 2) / den);
    if (ticks > 4095) ticks = 4095;
    return (uint16_t)ticks;
}

// Index of the servo on PCA channel ch, or -1.
inline int servoForChannel(const cal::ServoCalib *table, uint8_t ch) {
    for (int i = 0; i < hw::kServos; i++)
        if (table[i].channel == ch) return i;
    return -1;
}

}  // namespace servo
