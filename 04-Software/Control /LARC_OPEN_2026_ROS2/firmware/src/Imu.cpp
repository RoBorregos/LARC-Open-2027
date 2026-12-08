#include "Imu.h"

#include <math.h>

namespace {
constexpr uint8_t kMaxEventsPerUpdate = 8;       // drain the queue so the yaw is never stale (original)
constexpr uint32_t kRecoveredShowMs = 2000;      // HEALTH reports RECOVERED this long after a re-init
}  // namespace

float Imu::wrapDeg(float a) {
    a = fmodf(a, 360.0f);
    if (a < 0.0f) a += 360.0f;
    if (a > 180.0f) a -= 360.0f;
    return a;
}

void Imu::pulseReset() {
    if (hw::kBnoRstPin == hw::kNoPin) return;   // not wired: the soft re-init in connect() is all we have
    pinMode(hw::kBnoRstPin, OUTPUT);
    digitalWrite(hw::kBnoRstPin, LOW);
    delay(10);
    digitalWrite(hw::kBnoRstPin, HIGH);
}

bool Imu::enableReports() {
    if (!bno_.enableReport(SH2_GAME_ROTATION_VECTOR, cal::kBnoReportUs)) return false;   // no magnetometer
    sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG);                          // as the original
    return true;
}

bool Imu::connect() {
    const uint8_t addrs[2] = {hw::kBnoAddrPrimary, hw::kBnoAddrSecondary};
    for (uint8_t a : addrs) {
        Wire2.beginTransmission(a);
        if (Wire2.endTransmission() != 0) continue;   // cheap probe before the slow SH-2 handshake
        if (bno_.begin_I2C(a, &Wire2) && enableReports()) return true;
    }
    return false;
}

bool Imu::begin() {
    Wire2.begin();
    Wire2.setClock(hw::kBnoI2cHz);
    pulseReset();
    delay(hw::kBnoRstPin == hw::kNoPin ? 100 : 500);   // SH-2 boot margin after power-up / reset
    lastTryMs_ = millis();
    if (connect()) {
        state_ = proto::BNO_OK;
        first_ = true;
        lastEventMs_ = millis();
        return true;
    }
    state_ = proto::BNO_ABSENT;
    return false;
}

void Imu::handle(const sh2_SensorValue_t &v) {
    if (v.sensorId != SH2_GAME_ROTATION_VECTOR) return;
    const float qw = v.un.gameRotationVector.real, qx = v.un.gameRotationVector.i,
                qy = v.un.gameRotationVector.j, qz = v.un.gameRotationVector.k;
    const float rawYawDeg = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz)) * (180.0f / PI);
    float rawNeg = -wrapDeg(rawYawDeg);
    if (reanchor_ && !first_) offsetDeg_ = wrapDeg(yawDeg_ - rawNeg);   // keep the heading continuous
    reanchor_ = false;
    rawNeg = wrapDeg(rawNeg + offsetDeg_);
    if (first_) {
        yawDeg_ = rawNeg;
        first_ = false;
    } else {
        yawDeg_ = wrapDeg(yawDeg_ + cal::kImuYawAlpha * wrapDeg(rawNeg - yawDeg_));
    }
    samples_++;
}

void Imu::update(uint32_t nowMs) {
    if (forceReset_) {
        forceReset_ = false;
        state_ = proto::BNO_RESETTING;
        lastTryMs_ = nowMs - cal::kBnoRetryMs;   // try right away
    }

    switch (state_) {
        case proto::BNO_ABSENT:
        case proto::BNO_STALLED:
        case proto::BNO_RESETTING: {
            if (nowMs - lastTryMs_ < (state_ == proto::BNO_ABSENT ? cal::kBnoRetryMs : 100u)) return;
            lastTryMs_ = nowMs;
            const bool wasAbsent = state_ == proto::BNO_ABSENT && first_;
            pulseReset();
            if (connect()) {
                if (!wasAbsent) resets_++;
                reanchor_ = true;
                lastEventMs_ = millis();
                recoveredAtMs_ = lastEventMs_;
                state_ = wasAbsent ? proto::BNO_OK : proto::BNO_RECOVERED;
            } else if (state_ != proto::BNO_ABSENT) {
                state_ = proto::BNO_RESETTING;   // keep trying every kBnoRetryMs; yaw stays frozen meanwhile
                if (nowMs - lastEventMs_ > 10u * cal::kBnoRetryMs) state_ = proto::BNO_ABSENT;
            }
            return;
        }
        default: break;
    }

    if (bno_.wasReset()) {   // the chip rebooted by itself (supply dip / ESD): reports are lost
        brownouts_++;
        enableReports();
        reanchor_ = true;
        lastEventMs_ = nowMs;
    }
    sh2_SensorValue_t v;
    bool got = false;
    for (uint8_t i = 0; i < kMaxEventsPerUpdate && bno_.getSensorEvent(&v); ++i) {
        got = true;
        handle(v);
    }
    if (got) {
        lastEventMs_ = nowMs;
        if (state_ == proto::BNO_RECOVERED && nowMs - recoveredAtMs_ > kRecoveredShowMs) state_ = proto::BNO_OK;
    } else if (nowMs - lastEventMs_ > cal::kBnoStallMs) {
        state_ = proto::BNO_STALLED;
        lastTryMs_ = nowMs - cal::kBnoRetryMs;
    }
}
