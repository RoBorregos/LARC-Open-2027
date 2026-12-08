// Jetson <-> Teensy serial protocol: C++ mirror of ros2_ws/src/larc_core/larc_core/protocol.py.
// docs/PROTOCOL.md is the spec; test/test_native checks this file against golden frames generated
// by protocol.py (tools/gen_golden.py), so a change on either side fails a test.
//
//   v2  AA 55 | 02 | SEQ | PHASE | PAYLOAD | STATUS | CRC8                 (original VisionProtocol, kept bit-exact)
//   v3  AA 55 | 03 | SEQ | TYPE  | LEN | PAYLOAD[LEN] | CRC8              (LEN <= 64, little-endian fields)
//   CRC-8 poly 0x07, init 0, MSB first, over VER..PAYLOAD.
//
// Pure C++ (no Arduino headers) so it builds for the native unit tests.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace proto {

constexpr uint8_t SOF1 = 0xAA, SOF2 = 0x55;
constexpr uint8_t V2 = 0x02, V3 = 0x03;
constexpr uint8_t V2_LEN = 8;
constexpr uint8_t V3_MAX_PAYLOAD = 64;
constexpr uint8_t V3_OVERHEAD = 7;

// v2
constexpr uint8_t PHASE_IDLE = 0, PHASE_BEANS = 1, PHASE_BENEFITS = 2, PHASE_HALT = 3;
constexpr uint8_t SEP_NEUTRAL = 0, SEP_LEFT = 1, SEP_RIGHT = 2, SEP_INVALID = 3;
constexpr uint8_t ST_RESERVED = 0x80;

// v3 message types
constexpr uint8_t CMD_DRIVE = 0x10, CMD_ACT = 0x11, HEARTBEAT = 0x12, ESTOP = 0x13, CMD_WHEELS = 0x14, TEST = 0x20;
constexpr uint8_t TELEM_FAST = 0x80, TELEM_SENSORS = 0x81, HEALTH = 0x82, ACK = 0x83, LOG = 0x84;

constexpr uint8_t DRIVE_FLAG_HEADING_HOLD = 0x01, DRIVE_FLAG_OPEN_LOOP = 0x02;
constexpr uint8_t ELEV_STOP = 0, ELEV_UP = 1, ELEV_DOWN = 2;
enum ElevState : uint8_t { EL_UNKNOWN = 0, EL_UP = 1, EL_DOWN = 2, EL_MOVING_UP = 3, EL_MOVING_DOWN = 4, EL_FAULT = 5 };

// TEST ids
constexpr uint8_t T_MOTOR_PWM = 0x01, T_MOTOR_RPM = 0x02, T_SERVO_US = 0x03, T_SERVO_DEG = 0x04, T_ELEVATOR = 0x05,
                  T_TOF_RESCAN = 0x06, T_BNO_RESET = 0x07, T_ENC_ZERO = 0x08, T_SERVO_LIMITS = 0x09,
                  T_WHEEL_GAINS = 0x0A, T_SAVE_CONFIG = 0x0B, T_SERVO_POSE = 0x0C, T_SERVO_POSE_SET = 0x0D,
                  T_YAW_GAINS = 0x0E;

constexpr uint8_t ACK_OK = 0, ACK_BAD_ARGS = 1, ACK_BUSY = 2, ACK_ESTOP = 3, ACK_UNKNOWN = 4;
constexpr uint8_t NO_ACK = 0xFF;   // internal: command is not acknowledged (streamed commands)

// TELEM_FAST flags
constexpr uint8_t TF_LINK_UP = 0x01, TF_ESTOP = 0x02, TF_HEADING_HOLD = 0x04, TF_OPEN_LOOP = 0x08, TF_IMU_OK = 0x10;

enum ResetCause : uint8_t { RC_UNKNOWN = 0, RC_POWER_ON, RC_WATCHDOG, RC_LOCKUP, RC_SOFTWARE, RC_PIN, RC_BROWNOUT,
                            RC_JTAG, RC_TEMP, RC_CSU };
enum BnoState : uint8_t { BNO_ABSENT = 0, BNO_OK = 1, BNO_STALLED = 2, BNO_RESETTING = 3, BNO_RECOVERED = 4 };

// Argument ranges, identical to protocol.TEST_RANGES (user units).
namespace range {
constexpr int MOTOR_MAX = 3;
constexpr int PWM_MAX = 255;
constexpr int RPM10_MAX = 2000;
constexpr int TEST_MS_MAX = 10000;
constexpr int SERVO_CH_MAX = 15;
constexpr int SERVO_US_MIN = 400, SERVO_US_MAX = 2600;
constexpr int DEG10_MAX = 1800;
constexpr int SERVO_ID_MAX = 4;
constexpr int ELEV_MS_MAX = 15000;
constexpr float GAIN_MAX = 100.0f;
constexpr float OMEGA_MAX = 1.0f;     // yaw_gains omega_max (normalized)
}  // namespace range

inline uint8_t crc8(const uint8_t *data, size_t n) {
    uint8_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

// ---------------------------------------------------------------- little-endian helpers
struct Writer {
    uint8_t *p;
    size_t n = 0;
    explicit Writer(uint8_t *buf) : p(buf) {}
    void u8(uint8_t v) { p[n++] = v; }
    void u16(uint16_t v) { u8((uint8_t)v); u8((uint8_t)(v >> 8)); }
    void i16(int16_t v) { u16((uint16_t)v); }
    void u32(uint32_t v) { u16((uint16_t)v); u16((uint16_t)(v >> 16)); }
    void i32(int32_t v) { u32((uint32_t)v); }
    void f32(float v) { uint32_t u; memcpy(&u, &v, 4); u32(u); }
};

struct Reader {
    const uint8_t *p;
    size_t n, i = 0;
    bool ok = true;
    Reader(const uint8_t *buf, size_t len) : p(buf), n(len) {}
    bool need(size_t k) { if (i + k > n) ok = false; return ok; }
    uint8_t u8() { return need(1) ? p[i++] : 0; }
    uint16_t u16() { if (!need(2)) return 0; uint16_t v = (uint16_t)(p[i] | (p[i + 1] << 8)); i += 2; return v; }
    int16_t i16() { return (int16_t)u16(); }
    uint32_t u32() { uint32_t lo = u16(); uint32_t hi = u16(); return lo | (hi << 16); }
    float f32() { uint32_t u = u32(); float f; memcpy(&f, &u, 4); return f; }
    bool done() const { return ok && i == n; }   // consumed exactly the payload
};

// ---------------------------------------------------------------- frames
struct Frame {
    uint8_t version = 0;
    uint8_t seq = 0;
    uint8_t type = 0;      // v3 TYPE, or v2 PHASE
    uint8_t len = 0;
    uint8_t payload[V3_MAX_PAYLOAD] = {0};
    uint8_t status = 0;    // v2 only
};

// Returns the frame length written to out (needs len + 7 bytes).
inline size_t encodeV3(uint8_t *out, uint8_t seq, uint8_t type, const uint8_t *payload, uint8_t len) {
    if (len > V3_MAX_PAYLOAD) return 0;
    out[0] = SOF1;
    out[1] = SOF2;
    out[2] = V3;
    out[3] = seq;
    out[4] = type;
    out[5] = len;
    if (len) memcpy(out + 6, payload, len);
    out[6 + len] = crc8(out + 2, (size_t)4 + len);
    return (size_t)V3_OVERHEAD + len;
}

inline size_t encodeV2(uint8_t *out, uint8_t seq, uint8_t phase, uint8_t payload, uint8_t status) {
    out[0] = SOF1; out[1] = SOF2; out[2] = V2; out[3] = seq; out[4] = phase; out[5] = payload; out[6] = status;
    out[7] = crc8(out + 2, 5);
    return V2_LEN;
}

inline bool v2ReservedOk(uint8_t phase, uint8_t payload, uint8_t status) {
    if (status & ST_RESERVED) return false;
    if (phase == PHASE_IDLE || phase == PHASE_HALT) return payload == 0;
    if (phase == PHASE_BEANS) return (payload & 0xF0) == 0;
    if (phase == PHASE_BENEFITS) return (payload & 0xF8) == 0;
    return false;
}

// Byte-at-a-time parser for v2 + v3, same resync rules as protocol.FrameParser: on any error drop one byte
// and skip to the next 0xAA.
class FrameParser {
public:
    uint32_t errCrc = 0, errVersion = 0, errReserved = 0, errLength = 0;

    // Calls onFrame(const Frame&) for every complete valid frame. Returns the number of frames.
    template <class F>
    int feed(uint8_t b, F &&onFrame) {
        if (n_ >= sizeof(buf_)) resync(1);   // cannot happen with LEN <= 64, belt and braces
        buf_[n_++] = b;
        int frames = 0;
        for (;;) {
            int r = tryParse();
            if (r == 0) break;
            if (r == 2) { onFrame(frame_); frames++; }
        }
        return frames;
    }

    template <class F>
    int feed(const uint8_t *data, size_t len, F &&onFrame) {
        int k = 0;
        for (size_t i = 0; i < len; i++) k += feed(data[i], onFrame);
        return k;
    }

    size_t buffered() const { return n_; }

private:
    uint8_t buf_[V3_OVERHEAD + V3_MAX_PAYLOAD + 1] = {0};
    size_t n_ = 0;
    Frame frame_;

    void drop(size_t k) {
        if (k >= n_) { n_ = 0; return; }
        memmove(buf_, buf_ + k, n_ - k);
        n_ -= k;
    }
    void resync(size_t k) {
        size_t i = k;
        while (i < n_ && buf_[i] != SOF1) i++;
        drop(i);
    }

    // 0 = need more bytes, 1 = consumed garbage (try again), 2 = frame_ ready
    int tryParse() {
        if (n_ == 0) return 0;
        if (buf_[0] != SOF1) { resync(0); return n_ ? 1 : 0; }
        if (n_ < 3) return 0;
        if (buf_[1] != SOF2) { resync(1); return 1; }
        const uint8_t ver = buf_[2];
        if (ver == V2) {
            if (n_ < V2_LEN) return 0;
            if (crc8(buf_ + 2, 5) != buf_[7]) { errCrc++; resync(1); return 1; }
            const uint8_t phase = buf_[4], payload = buf_[5], status = buf_[6];
            if (phase > PHASE_HALT || !v2ReservedOk(phase, payload, status)) { errReserved++; resync(1); return 1; }
            frame_.version = V2; frame_.seq = buf_[3]; frame_.type = phase; frame_.len = 1;
            frame_.payload[0] = payload; frame_.status = status;
            drop(V2_LEN);
            return 2;
        }
        if (ver == V3) {
            if (n_ < 6) return 0;
            const uint8_t len = buf_[5];
            if (len > V3_MAX_PAYLOAD) { errLength++; resync(1); return 1; }
            if (n_ < (size_t)V3_OVERHEAD + len) return 0;
            if (crc8(buf_ + 2, (size_t)4 + len) != buf_[6 + len]) { errCrc++; resync(1); return 1; }
            frame_.version = V3; frame_.seq = buf_[3]; frame_.type = buf_[4]; frame_.len = len; frame_.status = 0;
            memcpy(frame_.payload, buf_ + 6, len);
            drop((size_t)V3_OVERHEAD + len);
            return 2;
        }
        errVersion++;
        resync(1);
        return 1;
    }
};

// ---------------------------------------------------------------- uplink payloads
struct TelemFast {            // "<I4i4hhB" = 31 bytes
    uint32_t ms;
    int32_t ticks[4];
    int16_t rpm10[4];
    int16_t yawCdeg;
    uint8_t flags;
};
constexpr uint8_t TELEM_FAST_LEN = 31;

inline uint8_t pack(const TelemFast &t, uint8_t *out) {
    Writer w(out);
    w.u32(t.ms);
    for (int i = 0; i < 4; i++) w.i32(t.ticks[i]);
    for (int i = 0; i < 4; i++) w.i16(t.rpm10[i]);
    w.i16(t.yawCdeg);
    w.u8(t.flags);
    return (uint8_t)w.n;
}

struct TelemSensors {         // "<4H4BBBBH" = 17 bytes
    uint16_t tofMm[4];        // TOF_ORDER: FR, FL, RL, RR; 0xFFFF = no reading
    uint8_t tofStatus[4];
    uint8_t ir;               // bit i = IR_ORDER[i]: FL, FR, RL, RR
    uint8_t limits;           // bit0 top (Limit1), bit1 bottom (Limit2)
    uint8_t elevator;         // ElevState
    uint16_t batteryMv;       // 0 = not measured
};
constexpr uint8_t TELEM_SENSORS_LEN = 17;

inline uint8_t pack(const TelemSensors &s, uint8_t *out) {
    Writer w(out);
    for (int i = 0; i < 4; i++) w.u16(s.tofMm[i]);
    for (int i = 0; i < 4; i++) w.u8(s.tofStatus[i]);
    w.u8(s.ir);
    w.u8(s.limits);
    w.u8(s.elevator);
    w.u16(s.batteryMv);
    return (uint8_t)w.n;
}

struct Health {               // "<IBBHBBBBHHHBB" = 20 bytes
    uint32_t uptimeMs;
    uint8_t resetCause, bnoState;
    uint16_t bnoResets;
    uint8_t tofOkMask, pcaOk, linkUp, estop;
    uint16_t loopUsMax, rxBadCrc, brownouts;
    uint8_t fwMajor, fwMinor;
};
constexpr uint8_t HEALTH_LEN = 20;

inline uint8_t pack(const Health &h, uint8_t *out) {
    Writer w(out);
    w.u32(h.uptimeMs);
    w.u8(h.resetCause); w.u8(h.bnoState);
    w.u16(h.bnoResets);
    w.u8(h.tofOkMask); w.u8(h.pcaOk); w.u8(h.linkUp); w.u8(h.estop);
    w.u16(h.loopUsMax); w.u16(h.rxBadCrc); w.u16(h.brownouts);
    w.u8(h.fwMajor); w.u8(h.fwMinor);
    return (uint8_t)w.n;
}

}  // namespace proto
