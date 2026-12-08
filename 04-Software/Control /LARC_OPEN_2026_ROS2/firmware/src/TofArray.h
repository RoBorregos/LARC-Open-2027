// 4x VL53L1X behind the TCA9548A (Adafruit_VL53L1X, as the original lib/sensors/tof). Protocol order
// FR, FL, RL, RR on TCA channels {0, 2, 3, 4}. Polled round-robin, one sensor per update() call, so a slow
// or missing sensor never costs more than one I2C transaction per loop.
#pragma once
#include <Adafruit_VL53L1X.h>
#include <Arduino.h>

#include "Calibration.h"
#include "Drivers.h"
#include "HardwareMap.h"

class TofArray {
public:
    static constexpr uint16_t kNone = 0xFFFF;

    explicit TofArray(Tca9548a &mux) : mux_(mux) {}
    uint8_t begin();                 // returns the ok mask
    void update(uint32_t nowMs);
    uint8_t okMask() const { return okMask_; }
    uint16_t mm(uint8_t i) const { return mm_[i]; }
    uint8_t status(uint8_t i) const { return status_[i]; }
    void requestRescan() { rescan_ = true; }

private:
    bool beginOne(uint8_t i);
    void readOne(uint8_t i);

    Tca9548a &mux_;
    Adafruit_VL53L1X dev_[hw::kTofCount];
    uint16_t mm_[hw::kTofCount] = {kNone, kNone, kNone, kNone};
    uint8_t status_[hw::kTofCount] = {255, 255, 255, 255};
    uint8_t okMask_ = 0;
    uint8_t next_ = 0;
    uint8_t fails_[hw::kTofCount] = {0};
    uint32_t lastPollMs_ = 0, lastRetryMs_ = 0;
    bool rescan_ = false;
};
