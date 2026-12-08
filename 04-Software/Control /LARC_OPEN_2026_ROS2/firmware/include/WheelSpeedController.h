// Closed-loop rpm control of one wheel: setpoint ramp + feedforward + PI(D) with anti-windup.
// Line-for-line port of the original lib/controllers/WheelSpeedController.cpp (RoBorregos, 2ab38ec);
// only the Arduino-isms (constrain) are replaced so it builds natively for the unit tests.
// rpm here is in CONTROLLER units (edges / (4 * gains.ppr)), see Kinematics.h.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "Calibration.h"

class WheelSpeedController {
public:
    using Gains = cal::WheelGains;

    explicit WheelSpeedController(const Gains &gains = cal::kWheelDefaults[0]) : g_(gains) {}

    void setGains(const Gains &g) { g_ = g; }
    const Gains &gains() const { return g_; }

    void reset(long ticks, uint32_t nowUs) {
        lastTicks_ = ticks;
        lastUs_ = nowUs;
        rpmFilt_ = 0.0f;
        spRamped_ = 0.0f;
        integral_ = 0.0f;
        lastError_ = 0.0f;
        output_ = 0;
    }
    void rebaseTicks(long ticks) { lastTicks_ = ticks; }   // after the encoder is zeroed

    // targetRpm is signed (sign = motor direction). Returns signed PWM [-255, 255].
    int update(float targetRpm, long ticks, uint32_t nowUs) {
        const uint32_t dtUs = nowUs - lastUs_;
        if (dtUs == 0) return output_;
        const float dt = dtUs * 1e-6f;

        if (fabsf(targetRpm) < cal::kMinRpm) targetRpm = 0.0f;

        const long dTicks = ticks - lastTicks_;
        lastTicks_ = ticks;
        lastUs_ = nowUs;
        lastDirection_ = dTicks > 0 ? 1 : (dTicks < 0 ? -1 : lastDirection_);

        // Edges per second -> rpm, same units as measureRPM() in the calibration sketches
        const float rpmRaw = (float)labs(dTicks) * 60.0f / (dt * 4.0f * g_.ppr);
        rpmFilt_ += cal::kRpmAlpha * (rpmRaw - rpmFilt_);

        // Ramp only when speeding up; slowing down and stopping are immediate
        const float prevSp = spRamped_;
        if (targetRpm * spRamped_ < 0.0f) spRamped_ = 0.0f;
        if (fabsf(targetRpm) <= fabsf(spRamped_)) {
            spRamped_ = targetRpm;
        } else {
            const float step = fminf(cal::kSpRampRpmS * dt, fabsf(targetRpm) - fabsf(spRamped_));
            spRamped_ += copysignf(step, targetRpm);
        }

        if (spRamped_ == 0.0f || prevSp * spRamped_ < 0.0f) {
            integral_ = 0.0f;
            lastError_ = 0.0f;
        }
        if (spRamped_ == 0.0f) {
            output_ = 0;
            return output_;
        }

        // Work on magnitudes in the commanded direction, output never reverses the wheel
        const float sp = fabsf(spRamped_);
        const float error = sp - rpmFilt_;
        const float ff = g_.ffOffset + g_.ffSlope * sp;
        const float deriv = (error - lastError_) / dt;
        const float u = ff + g_.kp * error + g_.ki * integral_ + g_.kd * deriv;

        // Anti-windup: integrate only while not saturated
        if (u > 0.0f && u < 255.0f && g_.ki > 0.0f) {
            integral_ += error * dt;
            const float lim = g_.iMaxPwm / g_.ki;
            integral_ = clampf(integral_, -lim, lim);
        }
        lastError_ = error;

        const int pwm = (int)clampf(u, 0.0f, 255.0f);
        output_ = (spRamped_ > 0.0f) ? pwm : -pwm;
        return output_;
    }

    float rpm() const { return rpmFilt_; }                                  // magnitude, controller units
    float rpmSigned() const { return rpmFilt_ * (float)lastDirection_; }   // signed by the encoder direction
    float setpoint() const { return spRamped_; }
    int output() const { return output_; }

private:
    static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

    Gains g_;
    long lastTicks_ = 0;
    uint32_t lastUs_ = 0;
    float rpmFilt_ = 0.0f;
    float spRamped_ = 0.0f;
    float integral_ = 0.0f;
    float lastError_ = 0.0f;
    int output_ = 0;
    int lastDirection_ = 1;
};
