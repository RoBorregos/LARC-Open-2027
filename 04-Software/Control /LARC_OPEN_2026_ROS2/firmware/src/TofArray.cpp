#include "TofArray.h"

namespace {
constexpr uint8_t kMaxFails = 25;           // consecutive I2C failures before a sensor is marked down
constexpr uint32_t kRetryDownMs = 3000;     // re-init attempt period for sensors that are down
}  // namespace

bool TofArray::beginOne(uint8_t i) {
    if (!mux_.select(hw::kTofTcaChannel[i])) return false;
    if (cal::kTofMuxSettleUs) delayMicroseconds(cal::kTofMuxSettleUs);
    bool ok = dev_[i].begin(hw::kTofAddress, &mux_.wire()) && dev_[i].startRanging();
    if (ok && cal::kTofTimingBudgetMs) ok = dev_[i].setTimingBudget(cal::kTofTimingBudgetMs);
    if (!ok) mux_.invalidate();
    fails_[i] = 0;
    return ok;
}

uint8_t TofArray::begin() {
    okMask_ = 0;
    for (uint8_t i = 0; i < hw::kTofCount; i++) {
        if (beginOne(i)) okMask_ |= (uint8_t)(1u << i);
        mm_[i] = kNone;
        status_[i] = 255;
    }
    lastRetryMs_ = millis();
    return okMask_;
}

void TofArray::readOne(uint8_t i) {
    if (!mux_.select(hw::kTofTcaChannel[i])) {
        if (++fails_[i] >= kMaxFails) okMask_ &= (uint8_t)~(1u << i);
        return;
    }
    if (!dev_[i].dataReady()) return;
    uint8_t st = 0;
    uint16_t raw = 0;
    const bool i2cOk = dev_[i].VL53L1X_GetRangeStatus(&st) == 0 && dev_[i].VL53L1X_GetDistance(&raw) == 0;
    dev_[i].clearInterrupt();
    if (!i2cOk) {
        mux_.invalidate();
        if (++fails_[i] >= kMaxFails) {
            okMask_ &= (uint8_t)~(1u << i);
            mm_[i] = kNone;
        }
        return;   // keep the last value (original)
    }
    fails_[i] = 0;
    status_[i] = st;
    switch (st) {
        case 0: break;
        case 2:   // signal fail
        case 4:   // phase out of bounds
        case 7:   // wrap-around: nothing in range
            mm_[i] = kNone;
            return;
        default: return;   // doubtful reading: keep the last value
    }
    if (raw == 0) return;
    mm_[i] = raw > cal::kTofMaxRangeMm ? kNone : raw;
}

void TofArray::update(uint32_t nowMs) {
    if (rescan_) {
        rescan_ = false;
        begin();
        return;
    }
    // re-init sensors that dropped out (unplugged cable, brown-out of the 2.8 V rail)
    if (okMask_ != (1u << hw::kTofCount) - 1 && nowMs - lastRetryMs_ > kRetryDownMs) {
        lastRetryMs_ = nowMs;
        for (uint8_t i = 0; i < hw::kTofCount; i++)
            if (!(okMask_ & (1u << i)) && beginOne(i)) {
                okMask_ |= (uint8_t)(1u << i);
                break;   // at most one slow init per call
            }
    }
    // kTofPeriodMs per full sweep: poll one sensor every period/4
    if (nowMs - lastPollMs_ < cal::kTofPeriodMs / hw::kTofCount) return;
    lastPollMs_ = nowMs;
    for (uint8_t k = 0; k < hw::kTofCount; k++) {
        const uint8_t i = next_;
        next_ = (uint8_t)((next_ + 1) % hw::kTofCount);
        if (okMask_ & (1u << i)) {
            readOne(i);
            return;
        }
    }
}
