// BNO085 heading hold, ported from the original Drive::update() step 3 + PIDController + br3ttb PID_v1
// (DIRECT, proportional on error, derivative on measurement, sample time Drive::kControlMs = 10 ms,
// output limits +-kOmegaMax). Angles in radians, yaw CCW positive (the original BNO085::getYaw()).
// The output omega is normalized: the wheel term is -omega * kMaxWheelRpm in controller rpm.
#pragma once
#include <math.h>
#include <stdint.h>

#include "Calibration.h"

namespace yaw {

constexpr float kPi = 3.14159265358979f;

inline float wrapPi(float a) {
    a = fmodf(a + kPi, 2.0f * kPi);
    if (a < 0.0f) a += 2.0f * kPi;
    return a - kPi;
}

// br3ttb Arduino PID_v1, the subset the robot used (AUTOMATIC, DIRECT, P_ON_E).
class PidV1 {
public:
    void setTunings(double Kp, double Ki, double Kd) {
        if (Kp < 0 || Ki < 0 || Kd < 0) return;
        const double ts = sampleMs_ / 1000.0;
        kp_ = Kp;
        ki_ = Ki * ts;
        kd_ = Kd / ts;
    }
    void setSampleTime(uint32_t ms) {
        if (ms == 0) return;
        const double ratio = (double)ms / (double)sampleMs_;
        ki_ *= ratio;
        kd_ /= ratio;
        sampleMs_ = ms;
    }
    void setOutputLimits(double lo, double hi) {
        if (lo >= hi) return;
        lo_ = lo;
        hi_ = hi;
        output_ = clamp(output_);
        outputSum_ = clamp(outputSum_);
    }
    // SetMode(MANUAL); SetMode(AUTOMATIC) with the given input/output (PID_v1 Initialize()).
    void initialize(double input, double output, uint32_t nowMs) {
        output_ = output;
        outputSum_ = clamp(output);
        lastInput_ = input;
        lastTime_ = nowMs - sampleMs_;
    }
    // Returns true when a new output was computed (PID_v1 Compute()).
    bool compute(double input, double setpoint, uint32_t nowMs) {
        if (nowMs - lastTime_ < sampleMs_) return false;
        const double error = setpoint - input;
        const double dInput = input - lastInput_;
        outputSum_ = clamp(outputSum_ + ki_ * error);
        double out = kp_ * error + outputSum_ - kd_ * dInput;
        output_ = clamp(out);
        lastInput_ = input;
        lastTime_ = nowMs;
        return true;
    }
    double output() const { return output_; }

private:
    double clamp(double v) const { return v > hi_ ? hi_ : (v < lo_ ? lo_ : v); }
    double kp_ = 0, ki_ = 0, kd_ = 0;
    uint32_t sampleMs_ = 100;   // PID_v1 default before setSampleTime
    double lo_ = 0, hi_ = 255;
    double output_ = 0, outputSum_ = 0, lastInput_ = 0;
    uint32_t lastTime_ = 0;
};

class YawHold {
public:
    YawHold() {
        pid_.setTunings(cal::kYawKp, cal::kYawKi, cal::kYawKd);   // constructed with the 100 ms default...
        pid_.setOutputLimits(-cal::kOmegaMax, cal::kOmegaMax);
        pid_.setSampleTime(cal::kYawSampleMs);                    // ...then Drive::begin sets kControlMs
    }

    // Runtime tuning (yaw_gains / EEPROM). PID_v1 SetTunings semantics: the integral sum is kept.
    void setGains(const cal::YawGains &g) {
        pid_.setTunings(g.kp, g.ki, g.kd);
        omegaMax_ = g.omegaMax;
        pid_.setOutputLimits(-omegaMax_, omegaMax_);
    }
    float omegaMax() const { return omegaMax_; }

    // Latch the target and restart the PID without a derivative kick (PIDController::resetToMeasurement).
    void engage(float yawRad, float targetRad, uint32_t nowMs) {
        target_ = wrapPi(targetRad);
        pid_.initialize(yawRad, 0.0, nowMs);
        prevYaw_ = yawRad;
        prevYawMs_ = nowMs;
        yawRate_ = 0.0f;
        engaged_ = true;
    }
    void disengage() { engaged_ = false; }
    bool engaged() const { return engaged_; }
    float target() const { return target_; }
    void setTarget(float targetRad) { target_ = wrapPi(targetRad); }

    // One control tick. closedLoop = the wheel PID is active (no minimum push then).
    float update(float yaw, uint32_t nowMs, bool closedLoop) {
        // BNO reports at 50 Hz and this loop runs faster: only refresh the rate on a new sample.
        if (yaw != prevYaw_) {
            const float dt = (nowMs - prevYawMs_) / 1000.0f;
            if (prevYawMs_ != 0 && dt > 0.0f) yawRate_ = wrapPi(yaw - prevYaw_) / dt;
            prevYaw_ = yaw;
            prevYawMs_ = nowMs;
        }
        if (!engaged_) return 0.0f;

        // PIDController::update with angle wrapping: shortest path across +-pi
        float m = wrapPi(yaw);
        const float sp = wrapPi(target_);
        const float e = sp - m;
        // Bug fix vs the original PIDController: it did `measurement -= 2pi` when error > pi, which makes the
        // error larger (e.g. yaw -3.0, target +3.0 -> error 12.3 instead of -0.28) so near +-180 deg the robot
        // turned the long way round. Moving the measurement next to the setpoint gives the shortest path.
        if (e > kPi) m += 2.0f * kPi;
        else if (e < -kPi) m -= 2.0f * kPi;
        pid_.compute(m, sp, nowMs);
        float omega = (float)pid_.output();

        // Small errors give an omega below the motors' deadband: push it to the minimum that moves them,
        // but only while stuck or drifting away (open loop only, see Drive.cpp).
        const float yawErr = wrapPi(target_ - yaw);
        const float deadband = cal::kYawDeadbandDeg * kPi / 180.0f;
        const float closingRate = cal::kYawRateClosingDegS * kPi / 180.0f;
        const bool closing = (yawErr * yawRate_) > 0.0f && fabsf(yawRate_) > closingRate;
        if (!closedLoop && fabsf(yawErr) > deadband && fabsf(omega) < cal::kOmegaMin && !closing)
            omega = (yawErr > 0.0f) ? cal::kOmegaMin : -cal::kOmegaMin;
        if (omega > omegaMax_) omega = omegaMax_;
        if (omega < -omegaMax_) omega = -omegaMax_;
        return omega;
    }

    float yawRate() const { return yawRate_; }

private:
    PidV1 pid_;
    float omegaMax_ = cal::kOmegaMax;
    float target_ = 0.0f;
    bool engaged_ = false;
    float prevYaw_ = 0.0f;
    uint32_t prevYawMs_ = 0;
    float yawRate_ = 0.0f;
};

}  // namespace yaw
