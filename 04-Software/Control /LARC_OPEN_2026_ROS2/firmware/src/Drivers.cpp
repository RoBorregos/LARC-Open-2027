#include "Drivers.h"

// ================================================================ DCMotor
void DCMotor::begin() {
    pinMode(p_.in1, OUTPUT);
    pinMode(p_.in2, OUTPUT);
    pinMode(p_.pwm, OUTPUT);
    pinMode(p_.encA, INPUT_PULLUP);
    pinMode(p_.encB, INPUT_PULLUP);
    enc_ = new Encoder(p_.encA, p_.encB);
    stop();
}

void DCMotor::drive(int speed, bool forward) {
    if (speed < 0) speed = 0;
    if (speed > 255) speed = 255;
    if (p_.invert) forward = !forward;
    digitalWrite(p_.in1, forward ? HIGH : LOW);   // FORWARD: in1 HIGH, in2 LOW
    digitalWrite(p_.in2, forward ? LOW : HIGH);   // BACKWARD: in1 LOW, in2 HIGH
    analogWrite(p_.pwm, speed);
}

void DCMotor::move(int speed) {
    last_ = speed;
    if (speed > 0) drive(speed, true);
    else if (speed < 0) drive(-speed, false);
    else stop();
}

void DCMotor::stop() {
    analogWrite(p_.pwm, 0);
    digitalWrite(p_.in1, LOW);
    digitalWrite(p_.in2, LOW);
    last_ = 0;
}

void DCMotor::brake() {
    digitalWrite(p_.in1, HIGH);
    digitalWrite(p_.in2, HIGH);
    analogWrite(p_.pwm, 0);
    last_ = 0;
}

// ================================================================ TCA9548A
bool Tca9548a::begin() {
    wire_.beginTransmission(addr_);
    return wire_.endTransmission() == 0;
}

bool Tca9548a::select(uint8_t ch) {
    if (ch > 7) return false;
    if (ch == current_) return true;
    wire_.beginTransmission(addr_);
    wire_.write((uint8_t)(1u << ch));
    const bool ok = wire_.endTransmission() == 0;   // only cache on success: a failed switch is retried
    current_ = ok ? ch : 255;
    return ok;
}

void Tca9548a::disableAll() {
    wire_.beginTransmission(addr_);
    wire_.write((uint8_t)0);
    wire_.endTransmission();
    current_ = 255;
}

// ================================================================ PCA9685
namespace {
constexpr uint8_t REG_MODE1 = 0x00, REG_MODE2 = 0x01, REG_LED0_ON_L = 0x06, REG_ALL_LED_ON_L = 0xFA,
                  REG_PRESCALE = 0xFE;
constexpr uint8_t MODE1_RESTART = 0x80, MODE1_AI = 0x20, MODE1_SLEEP = 0x10, MODE1_ALLCALL = 0x01;
constexpr uint8_t MODE2_OUTDRV = 0x04;
constexpr uint16_t FULL = 4096;
}  // namespace

bool Pca9685::endTx() {
    if (mux_.wire().endTransmission() == 0) return true;
    mux_.invalidate();   // the mux may not be on our channel any more: re-select next time
    return false;
}

bool Pca9685::write8(uint8_t reg, uint8_t v) {
    if (!sel()) return false;
    TwoWire &w = mux_.wire();
    w.beginTransmission(addr_);
    w.write(reg);
    w.write(v);
    return endTx();
}

uint8_t Pca9685::read8(uint8_t reg) {
    sel();
    TwoWire &w = mux_.wire();
    w.beginTransmission(addr_);
    w.write(reg);
    if (w.endTransmission(false) != 0) return 0;
    if (w.requestFrom(addr_, (uint8_t)1) != 1) return 0;
    return (uint8_t)w.read();
}

bool Pca9685::write4(uint8_t reg, uint16_t on, uint16_t off) {
    if (!sel()) return false;
    TwoWire &w = mux_.wire();
    w.beginTransmission(addr_);
    w.write(reg);
    w.write((uint8_t)(on & 0xFF));
    w.write((uint8_t)(on >> 8));
    w.write((uint8_t)(off & 0xFF));
    w.write((uint8_t)(off >> 8));
    return endTx();
}

bool Pca9685::begin(float freqHz, float oscHz) {
    osc_ = (uint32_t)oscHz;
    if (hw::kPcaOePin != hw::kNoPin) {
        pinMode(hw::kPcaOePin, OUTPUT);
        digitalWrite(hw::kPcaOePin, HIGH);   // OE active LOW: outputs held off while configuring
    }
    if (!sel()) { ok_ = false; return false; }
    TwoWire &w = mux_.wire();
    w.beginTransmission(addr_);
    ok_ = w.endTransmission() == 0;
    if (!ok_) return false;
    // asleep, auto-increment, ALLCALL off (frees 0x70 for the TCA9548A)
    write8(REG_MODE1, MODE1_SLEEP | MODE1_AI);
    write8(REG_MODE2, MODE2_OUTDRV);
    allOff();
    float p = ((float)osc_ / (4096.0f * freqHz)) + 0.5f - 1.0f;
    if (p < 3.0f) p = 3.0f;
    if (p > 255.0f) p = 255.0f;
    prescale_ = (uint8_t)p;
    const uint8_t mode = (uint8_t)((read8(REG_MODE1) & ~MODE1_RESTART & ~MODE1_ALLCALL) | MODE1_AI);
    write8(REG_MODE1, mode | MODE1_SLEEP);   // prescaler only writable asleep
    write8(REG_PRESCALE, prescale_);
    write8(REG_MODE1, mode & ~MODE1_SLEEP);
    delayMicroseconds(500);
    ok_ = write8(REG_MODE1, (mode & ~MODE1_SLEEP) | MODE1_RESTART);
    if (ok_ && hw::kPcaOePin != hw::kNoPin) digitalWrite(hw::kPcaOePin, LOW);
    return ok_;
}

bool Pca9685::writeUs(uint8_t channel, uint16_t us) {
    if (channel > 15) return false;
    if (us == 0) return off(channel);
    const uint64_t num = (uint64_t)us * (uint64_t)osc_;
    const uint64_t den = 1000000ULL * ((uint64_t)prescale_ + 1ULL);
    uint32_t ticks = (uint32_t)((num + den / 2) / den);
    if (ticks > FULL - 1) ticks = FULL - 1;
    const bool r = write4(REG_LED0_ON_L + 4 * channel, 0, (uint16_t)ticks);
    if (!r) ok_ = false;
    return r;
}

bool Pca9685::off(uint8_t channel) { return write4(REG_LED0_ON_L + 4 * channel, 0, FULL); }

void Pca9685::allOff() { write4(REG_ALL_LED_ON_L, 0, FULL); }

// ================================================================ Elevator
void ElevatorDrv::begin() {
    pinMode(hw::kElevatorIn1, OUTPUT);
    pinMode(hw::kElevatorIn2, OUTPUT);
    pinMode(hw::kElevatorPwm, OUTPUT);
    pinMode(hw::kLimitTop, INPUT);      // external pull-ups (StateMachineConfig.h)
    pinMode(hw::kLimitBottom, INPUT);
    stop();
}

bool ElevatorDrv::topPressed() const { return digitalRead(hw::kLimitTop) == hw::kLimitPressedLevel; }
bool ElevatorDrv::bottomPressed() const { return digitalRead(hw::kLimitBottom) == hw::kLimitPressedLevel; }

void ElevatorDrv::out(int pwm) {
    if (pwm > 0) {           // UP
        digitalWrite(hw::kElevatorIn1, LOW);
        digitalWrite(hw::kElevatorIn2, HIGH);
        analogWrite(hw::kElevatorPwm, min(pwm, 255));
    } else if (pwm < 0) {    // DOWN
        digitalWrite(hw::kElevatorIn1, HIGH);
        digitalWrite(hw::kElevatorIn2, LOW);
        analogWrite(hw::kElevatorPwm, min(-pwm, 255));
    } else {
        analogWrite(hw::kElevatorPwm, 0);
        digitalWrite(hw::kElevatorIn1, LOW);
        digitalWrite(hw::kElevatorIn2, LOW);
    }
}

void ElevatorDrv::stop() {
    out(0);
    cmd_ = proto::ELEV_STOP;
    testing_ = false;
    if (state_ == proto::EL_MOVING_UP || state_ == proto::EL_MOVING_DOWN) state_ = proto::EL_UNKNOWN;
}

void ElevatorDrv::command(uint8_t cmd, uint32_t nowMs) {
    if (cmd == cmd_) return;   // streamed at the command rate: only a change restarts the travel timer
    cmd_ = cmd;
    t0_ = nowMs;
    testing_ = false;
    if (cmd == proto::ELEV_STOP) stop();
}

void ElevatorDrv::test(int16_t pwm, uint16_t ms, uint32_t nowMs) {
    testing_ = true;
    testPwm_ = pwm;
    testUntil_ = nowMs + ms;
    cmd_ = proto::ELEV_STOP;
}

void ElevatorDrv::update(uint32_t nowMs, bool allowMotion) {
    if (!allowMotion) {
        if (cmd_ != proto::ELEV_STOP || testing_) stop();
        else out(0);
        return;
    }
    const bool top = cal::kElevatorUseTopLimit && topPressed();
    const bool bottom = cal::kElevatorUseBottomLimit && bottomPressed();
    if (testing_) {
        if ((int32_t)(nowMs - testUntil_) >= 0) {
            testing_ = false;
            out(0);
            state_ = proto::EL_UNKNOWN;
            return;
        }
        int pwm = testPwm_;
        if ((pwm > 0 && top) || (pwm < 0 && bottom)) pwm = 0;
        out(pwm);
        if (pwm > 0) state_ = proto::EL_MOVING_UP;
        else if (pwm < 0) state_ = proto::EL_MOVING_DOWN;
        return;
    }
    switch (cmd_) {
        case proto::ELEV_UP:
            if (state_ == proto::EL_UP || top || nowMs - t0_ >= cal::kElevatorTravelMs) {
                out(0);
                state_ = proto::EL_UP;   // reached by limit or by the proven travel time
            } else {
                out(cal::kElevatorPwm);
                state_ = proto::EL_MOVING_UP;
            }
            break;
        case proto::ELEV_DOWN:
            if (state_ == proto::EL_DOWN || bottom || nowMs - t0_ >= cal::kElevatorTravelMs) {
                out(0);
                state_ = proto::EL_DOWN;
            } else {
                out(-(int)cal::kElevatorPwm);
                state_ = proto::EL_MOVING_DOWN;
            }
            break;
        default:
            out(0);
            break;
    }
}

// ================================================================ IR
void IrSensors::begin() {
    pinMode(hw::kIrFL, INPUT);
    pinMode(hw::kIrFR, INPUT);
    pinMode(hw::kMuxSigRear, INPUT);
    pinMode(hw::kMuxSigFront, INPUT);
    for (uint8_t i = 0; i < 4; i++) pinMode(hw::kMuxS[i], OUTPUT);
}

uint16_t IrSensors::muxRead(uint8_t ch) {
    for (uint8_t i = 0; i < 4; i++) digitalWrite(hw::kMuxS[i], (ch >> i) & 1);
    delayMicroseconds(50);
    return analogRead(hw::kMuxSigRear);
}

uint8_t IrSensors::read() {
    bool det[4];
    raw_[0] = digitalRead(hw::kIrFL);
    raw_[1] = digitalRead(hw::kIrFR);
    det[0] = raw_[0] == HIGH;
    det[1] = raw_[1] == HIGH;
    raw_[2] = muxRead(hw::kIrRLMuxCh);
    raw_[3] = muxRead(hw::kIrRRMuxCh);
    det[2] = raw_[2] >= hw::kIrThreshRL;
    det[3] = raw_[3] >= hw::kIrThreshRR;
    uint8_t bits = 0;
    for (uint8_t i = 0; i < 4; i++) {
        const bool inv = (hw::kIrInvertMask >> i) & 1;
        if (det[i] != inv) bits |= (uint8_t)(1u << i);
    }
    return bits;
}

// ================================================================ watchdog / reset cause
#ifndef WDOG_WCR_WDE
#define WDOG_WCR_WDZST ((uint16_t)(1 << 0))
#define WDOG_WCR_WDE ((uint16_t)(1 << 2))
#define WDOG_WCR_SRS ((uint16_t)(1 << 4))
#define WDOG_WCR_WDA ((uint16_t)(1 << 5))
#define WDOG_WCR_WT(n) ((uint16_t)(((n) & 0xFF) << 8))
#endif

namespace sys {

uint8_t readResetCause() {
    const uint32_t srsr = SRC_SRSR;
    SRC_SRSR = srsr;   // write-1-to-clear, so the next boot reports its own cause
    if (srsr & ((1u << 4) | (1u << 7))) return proto::RC_WATCHDOG;   // WDOG_RST_B / WDOG3_RST_B
    if (srsr & (1u << 1)) return proto::RC_SOFTWARE;                   // LOCKUP_SYSRESETREQ (lockup or SYSRESETREQ)
    if (srsr & (1u << 8)) return proto::RC_TEMP;                       // TEMPSENSE_RST_B
    if (srsr & (1u << 2)) return proto::RC_CSU;                        // CSU_RESET_B
    if (srsr & ((1u << 5) | (1u << 6))) return proto::RC_JTAG;
    if (srsr & (1u << 3)) return proto::RC_PIN;                        // IPP_USER_RESET_B (program button)
    if (srsr & (1u << 0)) return proto::RC_POWER_ON;                   // IPP_RESET_B
    return proto::RC_UNKNOWN;
}

void watchdogBegin(uint32_t timeoutMs) {
    CCM_CCGR3 |= (3UL << 16);   // WDOG1 clock gate (CG8)
    WDOG1_WMCR = 0;             // disable the 16 s power-down counter
    uint32_t wt = timeoutMs / 500;
    wt = wt == 0 ? 0 : wt - 1;  // timeout = (WT + 1) * 0.5 s
    if (wt > 255) wt = 255;
    WDOG1_WCR = WDOG_WCR_WDZST | WDOG_WCR_SRS | WDOG_WCR_WDA | WDOG_WCR_WT(wt) | WDOG_WCR_WDE;
    watchdogFeed();
}

void watchdogFeed() {
    WDOG1_WSR = 0x5555;
    WDOG1_WSR = 0xAAAA;
}

}  // namespace sys
