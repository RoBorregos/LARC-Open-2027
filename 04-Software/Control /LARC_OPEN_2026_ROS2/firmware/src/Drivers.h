// Hardware drivers (Teensy only): motors + encoders, TCA9548A, PCA9685, elevator, IR, watchdog / reset cause.
// Behaviour copied from the original lib/DCmotors, lib/sensors/TCA9548A, lib/PCA9685, lib/Elevator,
// lib/sensors/IR, see docs/HARDWARE_MAP.md.
#pragma once
#include <Arduino.h>
#include <Encoder.h>
#include <Wire.h>

#include "Calibration.h"
#include "HardwareMap.h"
#include "Protocol.h"

// ---------------------------------------------------------------- DC motor + quadrature encoder (DCMotor)
class DCMotor {
public:
    explicit DCMotor(const hw::MotorPins &p) : p_(p) {}
    void begin();
    // signed PWM [-255, 255]; >0 FORWARD, <0 BACKWARD, 0 coast stop (DCMotor::move(int))
    void move(int speed);
    void stop();        // PWM 0, both inputs LOW (coast)
    void brake();       // both inputs HIGH
    long count() { return enc_ ? enc_->read() : 0; }
    void zero() { if (enc_) enc_->write(0); }
    int lastPwm() const { return last_; }

private:
    void drive(int speed, bool forward);
    hw::MotorPins p_;
    Encoder *enc_ = nullptr;
    int last_ = 0;
};

// ---------------------------------------------------------------- TCA9548A I2C mux
class Tca9548a {
public:
    Tca9548a(uint8_t addr, TwoWire &wire) : addr_(addr), wire_(wire) {}
    bool begin();
    bool select(uint8_t ch);   // cached: no bus traffic when already on ch
    void invalidate() { current_ = 255; }
    void disableAll();
    TwoWire &wire() { return wire_; }

private:
    uint8_t addr_;
    TwoWire &wire_;
    uint8_t current_ = 255;
};

// ---------------------------------------------------------------- PCA9685 servo driver (behind the TCA)
// Own driver like the original lib/PCA9685: it turns ALLCALL OFF, because the chip's ALLCALL address is
// 0x70 = the TCA9548A, which sits on the same bus (the Adafruit library leaves ALLCALL on).
class Pca9685 {
public:
    Pca9685(uint8_t addr, Tca9548a &mux, uint8_t muxCh) : addr_(addr), mux_(mux), ch_(muxCh) {}
    bool begin(float freqHz, float oscHz);
    bool ok() const { return ok_; }
    bool writeUs(uint8_t channel, uint16_t us);   // 0 = output off
    bool off(uint8_t channel);
    void allOff();
    uint8_t prescale() const { return prescale_; }

private:
    bool write8(uint8_t reg, uint8_t v);
    uint8_t read8(uint8_t reg);
    bool write4(uint8_t reg, uint16_t on, uint16_t off);
    bool sel() { return mux_.select(ch_); }
    bool endTx();
    uint8_t addr_;
    Tca9548a &mux_;
    uint8_t ch_;
    uint32_t osc_ = 25000000;
    uint8_t prescale_ = 0x1E;
    bool ok_ = false;
};

// ---------------------------------------------------------------- elevator (Elevator.cpp)
class ElevatorDrv {
public:
    void begin();
    void command(uint8_t cmd, uint32_t nowMs);            // proto::ELEV_STOP / UP / DOWN (latched until travel ends)
    void test(int16_t pwm, uint16_t ms, uint32_t nowMs);  // signed PWM, + = up
    void stop();
    void update(uint32_t nowMs, bool allowMotion);
    uint8_t state() const { return state_; }
    bool topPressed() const;
    bool bottomPressed() const;

private:
    void out(int pwmSigned);   // + up (IN1 LOW, IN2 HIGH), - down (IN1 HIGH, IN2 LOW), 0 stop
    uint8_t cmd_ = proto::ELEV_STOP;
    uint32_t t0_ = 0;
    int16_t testPwm_ = 0;
    uint32_t testUntil_ = 0;
    bool testing_ = false;
    uint8_t state_ = proto::EL_UNKNOWN;
};

// ---------------------------------------------------------------- IR (instances.cpp IRLine)
class IrSensors {
public:
    void begin();
    uint8_t read();   // bit0 FL, bit1 FR, bit2 RL, bit3 RR
    uint16_t raw(uint8_t i) const { return raw_[i]; }

private:
    uint16_t muxRead(uint8_t ch);
    uint16_t raw_[4] = {0};
};

// ---------------------------------------------------------------- watchdog + reset cause (i.MX RT1062)
namespace sys {
uint8_t readResetCause();         // proto::ResetCause from SRC_SRSR (then clears it)
void watchdogBegin(uint32_t timeoutMs);
void watchdogFeed();
}  // namespace sys
