// BNO085 on Wire2 (game rotation vector, 50 Hz). Port of the original lib/sensors/BNO085, with the blocking
// recover() loop (up to ~15 s of retries) replaced by a non-blocking state machine so a dead IMU can never
// stall the wheel loop or trip the watchdog: each update() does at most one connection attempt.
//
// Yaw convention = the original BNO085::getYaw(): -raw BNO yaw (CCW positive seen from above),
// EMA alpha 0.30, re-anchored after a chip reset so the heading does not jump.
#pragma once
#include <Adafruit_BNO08x.h>
#include <Arduino.h>
#include <Wire.h>

#include "Calibration.h"
#include "HardwareMap.h"
#include "Protocol.h"

class Imu {
public:
    bool begin();            // first connection attempt; the state machine keeps retrying if it fails
    void update(uint32_t nowMs);
    void requestReset() { forceReset_ = true; }   // TEST bno_reset

    bool ok() const { return state_ == proto::BNO_OK || state_ == proto::BNO_RECOVERED; }
    uint8_t state() const { return state_; }
    float yawRad() const { return yawDeg_ * (PI / 180.0f); }
    uint16_t resets() const { return resets_; }        // re-inits done by the firmware (stall / test)
    uint16_t brownouts() const { return brownouts_; }  // chip resets it reported by itself (wasReset)
    uint32_t sampleCount() const { return samples_; }

private:
    bool connect();          // one attempt on 0x4A then 0x4B (begin_I2C blocks ~0.3 s when it fails)
    bool enableReports();
    void pulseReset();
    void handle(const sh2_SensorValue_t &v);
    static float wrapDeg(float a);

    Adafruit_BNO08x bno_;    // no reset pin: RST is not wired (see HardwareMap.h)
    uint8_t state_ = proto::BNO_ABSENT;
    bool forceReset_ = false;
    bool first_ = true, reanchor_ = false;
    float yawDeg_ = 0.0f, offsetDeg_ = 0.0f;
    uint32_t lastEventMs_ = 0, lastTryMs_ = 0, recoveredAtMs_ = 0;
    uint16_t resets_ = 0, brownouts_ = 0;
    uint32_t samples_ = 0;
};
