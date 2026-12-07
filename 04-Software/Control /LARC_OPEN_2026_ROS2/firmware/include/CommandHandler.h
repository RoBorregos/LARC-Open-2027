// Downlink frame -> validated call on the robot. Pure C++ so the native tests can drive it with a mock.
// Validation mirrors larc_core.protocol.TEST_RANGES and larc_core.teensy_emulator: a command outside its
// range is NACKed with ACK_BAD_ARGS and has no effect.
#pragma once
#include <math.h>
#include <stdint.h>

#include "Protocol.h"

class CommandSink {
public:
    virtual ~CommandSink() {}
    virtual bool estopped() const = 0;

    // streamed / state commands (no ACK unless malformed)
    virtual void onEstop(bool engage) = 0;
    virtual void onHeartbeat(uint8_t status, uint32_t jetsonMs) = 0;
    virtual void onDrive(float vx, float vy, float wz, uint8_t flags) = 0;   // m/s, m/s, rad/s
    virtual void onWheels(const float rpmPhys[4]) = 0;
    virtual void onAct(uint8_t elevator, uint8_t intakes, uint8_t separator, uint8_t doors) = 0;
    virtual void onV2(uint8_t phase, uint8_t payload, uint8_t status) = 0;

    // component tests / calibration: return an ACK code
    virtual uint8_t testMotorPwm(uint8_t motor, int16_t pwm, uint16_t ms) = 0;
    virtual uint8_t testMotorRpm(uint8_t motor, float rpmPhys, uint16_t ms) = 0;
    virtual uint8_t testServoUs(uint8_t channel, uint16_t us) = 0;
    virtual uint8_t testServoDeg(uint8_t channel, uint16_t deg10) = 0;
    virtual uint8_t testServoPose(uint8_t servoId, uint8_t pose) = 0;
    virtual uint8_t testServoLimits(uint8_t channel, uint16_t minUs, uint16_t maxUs, uint16_t minDeg10,
                                    uint16_t maxDeg10) = 0;
    virtual uint8_t testElevator(int16_t pwm, uint16_t ms) = 0;
    virtual uint8_t testTofRescan() = 0;
    virtual uint8_t testBnoReset() = 0;
    virtual uint8_t testEncZero() = 0;
    virtual uint8_t testWheelGains(uint8_t wheel, float kp, float ki, float kd, float kff) = 0;
    virtual uint8_t testSaveConfig() = 0;
    virtual uint8_t testServoPoseSet(uint8_t servoId, uint8_t pose, uint16_t deg10) = 0;
    virtual uint8_t testYawGains(float kp, float ki, float kd, float omegaMax) = 0;
};

namespace cmd {

inline bool gainOk(float g) { return isfinite(g) && g >= 0.0f && g <= proto::range::GAIN_MAX; }

inline uint8_t handleTest(const proto::Frame &f, CommandSink &s) {
    using namespace proto;
    if (f.len < 1) return ACK_BAD_ARGS;
    const uint8_t id = f.payload[0];
    Reader r(f.payload + 1, f.len - 1);
    if (s.estopped() && (id == T_MOTOR_PWM || id == T_MOTOR_RPM || id == T_ELEVATOR)) return ACK_ESTOP;

    switch (id) {
        case T_MOTOR_PWM: {
            const uint8_t m = r.u8();
            const int16_t pwm = r.i16();
            const uint16_t ms = r.u16();
            if (!r.done() || m > range::MOTOR_MAX || pwm > range::PWM_MAX || pwm < -range::PWM_MAX ||
                ms > range::TEST_MS_MAX)
                return ACK_BAD_ARGS;
            return s.testMotorPwm(m, pwm, ms);
        }
        case T_MOTOR_RPM: {
            const uint8_t m = r.u8();
            const int16_t rpm10 = r.i16();
            const uint16_t ms = r.u16();
            if (!r.done() || m > range::MOTOR_MAX || rpm10 > range::RPM10_MAX || rpm10 < -range::RPM10_MAX ||
                ms > range::TEST_MS_MAX)
                return ACK_BAD_ARGS;
            return s.testMotorRpm(m, rpm10 / 10.0f, ms);
        }
        case T_SERVO_US: {
            const uint8_t ch = r.u8();
            const uint16_t us = r.u16();
            if (!r.done() || ch > range::SERVO_CH_MAX || us < range::SERVO_US_MIN || us > range::SERVO_US_MAX)
                return ACK_BAD_ARGS;
            return s.testServoUs(ch, us);
        }
        case T_SERVO_DEG: {
            const uint8_t ch = r.u8();
            const uint16_t d10 = r.u16();
            if (!r.done() || ch > range::SERVO_CH_MAX || d10 > range::DEG10_MAX) return ACK_BAD_ARGS;
            return s.testServoDeg(ch, d10);
        }
        case T_SERVO_POSE: {
            const uint8_t sid = r.u8();
            const uint8_t pose = r.u8();
            if (!r.done() || sid > range::SERVO_ID_MAX) return ACK_BAD_ARGS;
            if (pose > (sid == 2 ? 2 : 1)) return ACK_BAD_ARGS;   // only the separator has a third pose
            return s.testServoPose(sid, pose);
        }
        case T_SERVO_LIMITS: {
            const uint8_t ch = r.u8();
            const uint16_t minUs = r.u16(), maxUs = r.u16();
            const int16_t minD = r.i16(), maxD = r.i16();
            if (!r.done() || ch > range::SERVO_CH_MAX) return ACK_BAD_ARGS;
            if (minUs < range::SERVO_US_MIN || maxUs > range::SERVO_US_MAX || minUs >= maxUs) return ACK_BAD_ARGS;
            if (minD < 0 || maxD > range::DEG10_MAX || minD >= maxD) return ACK_BAD_ARGS;
            return s.testServoLimits(ch, minUs, maxUs, (uint16_t)minD, (uint16_t)maxD);
        }
        case T_ELEVATOR: {
            const int16_t pwm = r.i16();
            const uint16_t ms = r.u16();
            if (!r.done() || pwm > range::PWM_MAX || pwm < -range::PWM_MAX || ms > range::ELEV_MS_MAX)
                return ACK_BAD_ARGS;
            return s.testElevator(pwm, ms);
        }
        case T_TOF_RESCAN: return r.done() ? s.testTofRescan() : ACK_BAD_ARGS;
        case T_BNO_RESET: return r.done() ? s.testBnoReset() : ACK_BAD_ARGS;
        case T_ENC_ZERO: return r.done() ? s.testEncZero() : ACK_BAD_ARGS;
        case T_SAVE_CONFIG: return r.done() ? s.testSaveConfig() : ACK_BAD_ARGS;
        case T_WHEEL_GAINS: {
            const uint8_t w = r.u8();
            const float kp = r.f32(), ki = r.f32(), kd = r.f32(), kff = r.f32();
            if (!r.done() || !(w <= 3 || w == 255)) return ACK_BAD_ARGS;
            if (!gainOk(kp) || !gainOk(ki) || !gainOk(kd) || !gainOk(kff)) return ACK_BAD_ARGS;
            return s.testWheelGains(w, kp, ki, kd, kff);
        }
        case T_SERVO_POSE_SET: {
            const uint8_t sid = r.u8();
            const uint8_t pose = r.u8();
            const uint16_t d10 = r.u16();
            if (!r.done() || sid > range::SERVO_ID_MAX || d10 > range::DEG10_MAX) return ACK_BAD_ARGS;
            if (pose > (sid == 2 ? 2 : 1)) return ACK_BAD_ARGS;
            return s.testServoPoseSet(sid, pose, d10);
        }
        case T_YAW_GAINS: {
            const float kp = r.f32(), ki = r.f32(), kd = r.f32(), wmax = r.f32();
            if (!r.done() || !gainOk(kp) || !gainOk(ki) || !gainOk(kd)) return ACK_BAD_ARGS;
            if (!isfinite(wmax) || wmax <= 0.0f || wmax > range::OMEGA_MAX) return ACK_BAD_ARGS;
            return s.testYawGains(kp, ki, kd, wmax);
        }
        default: return ACK_UNKNOWN;
    }
}

// Returns the ACK result to send back, or proto::NO_ACK for streamed commands that were accepted.
inline uint8_t handle(const proto::Frame &f, CommandSink &s) {
    using namespace proto;
    if (f.version == V2) {
        s.onV2(f.type, f.payload[0], f.status);
        return NO_ACK;
    }
    Reader r(f.payload, f.len);
    switch (f.type) {
        case ESTOP: {
            const uint8_t e = r.u8();
            if (!r.done()) return ACK_BAD_ARGS;
            s.onEstop(e != 0);
            return ACK_OK;
        }
        case HEARTBEAT: {
            const uint8_t st = r.u8();
            const uint32_t ms = r.u32();
            if (!r.done()) return ACK_BAD_ARGS;
            s.onHeartbeat(st, ms);
            return NO_ACK;
        }
        case CMD_DRIVE: {
            const int16_t vx = r.i16(), vy = r.i16(), wz = r.i16();
            const uint8_t flags = r.u8();
            if (!r.done() || (flags & ~(DRIVE_FLAG_HEADING_HOLD | DRIVE_FLAG_OPEN_LOOP))) return ACK_BAD_ARGS;
            s.onDrive(vx / 1000.0f, vy / 1000.0f, wz / 1000.0f, flags);
            return NO_ACK;
        }
        case CMD_WHEELS: {
            float rpm[4];
            for (int i = 0; i < 4; i++) rpm[i] = r.i16() / 10.0f;
            if (!r.done()) return ACK_BAD_ARGS;
            s.onWheels(rpm);
            return NO_ACK;
        }
        case CMD_ACT: {
            const uint8_t el = r.u8(), in = r.u8(), sep = r.u8(), doors = r.u8();
            if (!r.done() || el > ELEV_DOWN || in > 3 || sep > SEP_RIGHT || doors > 3) return ACK_BAD_ARGS;
            s.onAct(el, in, sep, doors);
            return NO_ACK;
        }
        case TEST: return handleTest(f, s);
        default: return ACK_UNKNOWN;
    }
}

}  // namespace cmd
