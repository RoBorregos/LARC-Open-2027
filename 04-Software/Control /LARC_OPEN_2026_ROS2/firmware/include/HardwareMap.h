// Teensy 4.1 wiring of the LARC OPEN 2026 robot.
//
// Every number here is copied from the original RoBorregos firmware (commit 2ab38ec):
//   include/pins.h, src/subsystem/Drive/Drive.cpp (motor constructors), lib/Elevator/Elevator.cpp,
//   lib/sensors/BNO085/BNO085.cpp, src/robot/instances/instances.cpp.
// DO NOT change a value here without re-running the per-motor sign test on the robot
// (WebUI -> Component Tests -> Motors: "spin" each wheel, check direction + encoder sign).
// docs/HARDWARE_MAP.md explains each line and the known inconsistencies of the original code.
#pragma once
#include <stdint.h>

namespace hw {

constexpr uint8_t kNoPin = 255;

// ---------------------------------------------------------------- drive motors
// Drive.cpp:  m1_ul_(33, 34, 8, true, 0, 1)   M1  upper-left
//             m2_ur_(36, 35, 9, true, 13, 2)  M2  upper-right  (Drive.hpp's UR_ENC_A/B = limit pins 7/6 are
//                                                                dead constants; the constructor wins)
//             m3_ll_(37, 38, 10, true, 32, 31) M3 lower-left
//             m4_lr_(39, 40, 11, false, 21, 20) M4 lower-right
struct MotorPins {
    uint8_t in1, in2, pwm;
    bool invert;        // DCMotor::move flips FORWARD/BACKWARD when true
    uint8_t encA, encB; // PJRC Encoder(encA, encB), both INPUT_PULLUP
};

enum Wheel : uint8_t { UL = 0, UR = 1, LL = 2, LR = 3, kWheels = 4 };

constexpr MotorPins kMotor[kWheels] = {
    {33, 34, 8, true, 0, 1},     // M1 UL
    {36, 35, 9, true, 13, 2},    // M2 UR
    {37, 38, 10, true, 32, 31},  // M3 LL
    {39, 40, 11, false, 21, 20}, // M4 LR
};

// Encoder counts per wheel revolution used by the odometry (Drive.cpp setPPR).
constexpr float kOdomPpr[kWheels] = {475.0f, 482.0f, 495.0f, 475.0f};
constexpr float kWheelDiameterM = 0.109f;   // DriveConfig.h kWheelDiameter (CAD wheel is 96 mm: calibrate)

// ---------------------------------------------------------------- elevator (M5)
constexpr uint8_t kElevatorIn1 = 16;   // pins.h kElevator[0]
constexpr uint8_t kElevatorIn2 = 17;   // pins.h kElevator[1]
constexpr uint8_t kElevatorPwm = 12;   // pins.h kPwmPin[4]

// Limit switches, INPUT with external pull-ups, pressed reads HIGH (StateMachineConfig kLimitPressedLevel).
// Limit1 (pin 7) is the one the original code uses (StartState / test_elevator); Limit2 (pin 6) is wired but
// its role is unconfirmed in pins.h. Protocol bit0 "top" = Limit1, bit1 "bottom" = Limit2.
constexpr uint8_t kLimitTop = 7;       // pins.h kLimitSwitch  (Limit1)
constexpr uint8_t kLimitBottom = 6;    // pins.h kLimitSwitch2 (Limit2)
constexpr uint8_t kLimitPressedLevel = 1;

// ---------------------------------------------------------------- 74HC4067 analog mux (QTR + rear IR)
constexpr uint8_t kMuxSigFront = 26;   // SIG_A0, mux1
constexpr uint8_t kMuxSigRear = 22;    // SIG_A1, mux2 (instances.cpp: Mux74HC4067 mux(Pins::kMuxSig2))
constexpr uint8_t kMuxS[4] = {27, 28, 29, 30};

// IR "line" sensors, protocol order FL, FR, RL, RR (instances.cpp IRLine ir(...)):
//   FL, FR: direct GPIO, digitalRead HIGH = detected
//   RL, RR: mux2 channels 7 and 15, analogRead >= threshold (SensorConfig.h IRCalibration)
constexpr uint8_t kIrFL = 15;
constexpr uint8_t kIrFR = 14;
constexpr uint8_t kIrRLMuxCh = 7;
constexpr uint8_t kIrRRMuxCh = 15;
constexpr uint16_t kIrThreshRL = 112;  // kThreshBL
constexpr uint16_t kIrThreshRR = 50;   // kThreshBR
constexpr uint8_t kIrInvertMask = 0b0000;

// ---------------------------------------------------------------- I2C
// Wire (SDA 18 / SCL 19): TCA9548A 0x70 -> VL53L1X x4 + PCA9685.
constexpr uint8_t kTcaAddress = 0x70;
constexpr uint8_t kTofCount = 4;
// Protocol order (larc_core.protocol.TOF_ORDER): front_right, front_left, rear_left, rear_right
constexpr uint8_t kTofTcaChannel[kTofCount] = {0, 2, 3, 4};   // pins.h kToFchFR, FL, BL, BR
constexpr uint8_t kTofAddress = 0x29;

constexpr uint8_t kPcaAddress = 0x40;
constexpr uint8_t kPcaTcaChannel = 1;  // pins.h Servos::kTcaChannel
constexpr uint8_t kPcaOePin = kNoPin;  // OE not wired

// Wire2 (SDA 25 / SCL 24): BNO085 at 50 kHz (100 kHz never completed the SH-2 handshake on this board).
constexpr uint8_t kBnoAddrPrimary = 0x4A;
constexpr uint8_t kBnoAddrSecondary = 0x4B;
constexpr uint32_t kBnoI2cHz = 50000;
// BNO RST / INT are NOT wired (pins.h kBnoRstReserved = 255; INT would be pin 13 = UR encoder A).
// Set to the GPIO once RST is wired: the firmware then pulses it on a stall instead of a soft reset.
constexpr uint8_t kBnoRstPin = kNoPin;

// ---------------------------------------------------------------- servos (PCA9685 channels)
enum ServoId : uint8_t { INTAKE_UPPER = 0, INTAKE_LOWER = 1, SEPARATOR = 2, BENEFIT1 = 3, BENEFIT2 = 4, kServos = 5 };
constexpr uint8_t kServoChannel[kServos] = {6, 4, 3, 1, 2};   // pins.h Servos::k*Ch

// Battery sense: not wired on the original board (telemetry reports 0 mV = unknown).
constexpr uint8_t kBatteryPin = kNoPin;

static_assert(kServoChannel[0] != kServoChannel[1] && kServoChannel[2] != kServoChannel[3], "servo channels");

}  // namespace hw
