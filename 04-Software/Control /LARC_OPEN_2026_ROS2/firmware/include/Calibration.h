// Tunable values: compiled-in defaults (from the original constants.h / DriveConfig.h / SensorConfig.h),
// overridable at runtime by TEST frames (servo_limits, servo_pose_set, wheel_gains, yaw_gains) and persisted
// in EEPROM by save_config.
// ros2_ws/src/larc_bringup/config/calibration.yaml mirrors these defaults; the WebUI "push to Teensy"
// sends the YAML values here.
#pragma once
#include <stdint.h>

#include "HardwareMap.h"

namespace cal {

// ---------------------------------------------------------------- servos (constants.h ServoCalib)
struct ServoCalib {
    uint8_t channel;
    uint16_t minUs, maxUs;     // pulse at 0 deg / 180 deg
    uint16_t minDeg10, maxDeg10;  // mechanical limits (deg x10); every pose / test angle is clamped to them
};

// Poses (deg x10): index 0 = home / closed / neutral, 1 = deploy / open / left, 2 = right (separator only).
struct ServoPoses {
    uint8_t count;
    uint16_t deg10[3];
};

constexpr ServoCalib kServoDefaults[hw::kServos] = {
    {6, 500, 2500, 500, 1370},   // INTAKE_UPPER  50..137
    {4, 500, 2500, 500, 1680},   // INTAKE_LOWER  50..168
    {3, 500, 2500, 580, 1490},   // SEPARATOR     58..149
    {1, 500, 2500, 0, 1500},     // BENEFIT_1      0..150
    {2, 500, 2500, 100, 1600},   // BENEFIT_2     10..160
};

constexpr ServoPoses kServoPoses[hw::kServos] = {
    {2, {540, 930, 0}},       // intake upper: home, deploy
    {2, {610, 900, 0}},       // intake lower: home, deploy
    {3, {1010, 570, 1480}},   // separator: neutral, left (mature; 57 is clamped to the 58 limit), right (overmature)
    {2, {240, 1110, 0}},      // benefit 1 (left seen from the front): closed, open
    {2, {1530, 720, 0}},      // benefit 2 (right): closed, open
};

constexpr float kPcaOscHz = 25000000.0f;   // generic boards run 26-27 MHz: trim if pulses are off
constexpr float kServoPwmHz = 50.0f;

// ---------------------------------------------------------------- wheel speed loop (DriveConfig.h WheelPID)
struct WheelGains {
    float kp, ki, kd;
    float ffOffset, ffSlope;   // PWM = ffOffset + ffSlope * rpm
    float ppr;                 // "controller" ppr: rpm = edges / (4 * ppr)   (NOT the odometry ppr, see HARDWARE_MAP)
    float iMaxPwm;             // cap on ki * integral
};

//                                       kp    ki     kd    ffOff  ffSlope ppr     iMax
constexpr WheelGains kWheelDefaults[4] = {{0.5f, 0.6f, 0.0f, 32.0f, 1.05f, 190.0f, 255.0f},   // UL
                                          {0.5f, 0.6f, 0.0f, 30.0f, 1.05f, 188.0f, 255.0f},   // UR
                                          {0.5f, 0.18f, 0.0f, 8.0f, 1.85f, 188.0f, 40.0f},    // LL
                                          {0.5f, 0.8f, 0.0f, 32.0f, 1.30f, 189.0f, 255.0f}};  // LR

constexpr uint32_t kWheelTsMs = 50;       // same Ts as the calibration sketches
constexpr float kRpmAlpha = 0.2f;         // EMA on measured rpm
constexpr float kSpRampRpmS = 90.0f;      // setpoint ramp, speeding up only
constexpr float kMinRpm = 3.0f;           // |target| below this = 0
constexpr float kMaxWheelRpm = 120.0f;    // controller units; kinematics command 1.0 maps here

// ---------------------------------------------------------------- yaw hold (DriveConfig.h PID)
struct YawGains {
    float kp, ki, kd;
    float omegaMax;           // output limit, normalized (x kMaxWheelRpm)
};
constexpr float kYawKp = 1.2f, kYawKi = 0.002f, kYawKd = 0.04f;
constexpr uint32_t kYawSampleMs = 10;     // Drive::kControlMs, passed to PID_v1 SetSampleTime
constexpr float kOmegaMax = 0.25f;        // normalized (x kMaxWheelRpm)
constexpr float kOmegaMin = 0.12f;        // open loop only: minimum push that beats the motor deadband
constexpr float kYawDeadbandDeg = 1.5f;
constexpr float kYawRateClosingDegS = 5.0f;
constexpr float kImuYawAlpha = 0.30f;     // BNO085.cpp EMA on yaw

// ---------------------------------------------------------------- elevator (Elevator.cpp, StartState)
constexpr uint8_t kElevatorPwm = 150;     // value proven on hardware
// Travel is TIME based on this robot: StartState drives UP for kElevatorUpMs = 9000 ms and then stops.
// Limit1 (pin 7) is used by the original code as an operator switch ("lower while pressed", StartState
// stage 0 / test_elevator), not as an end-stop, and Limit2's role is unconfirmed, so both are only reported.
// Set a flag to true once a switch is confirmed to be a real end-stop at that end of travel.
constexpr uint32_t kElevatorTravelMs = 9000;
constexpr bool kElevatorUseTopLimit = false;     // true: Limit1 pressed stops UP
constexpr bool kElevatorUseBottomLimit = false;  // true: Limit2 pressed stops DOWN

// ---------------------------------------------------------------- ToF (tof.cpp)
constexpr uint16_t kTofMaxRangeMm = 4000; // report the sensor's range; the host clips (original clipped at 600)
constexpr uint32_t kTofPeriodMs = 20;
constexpr uint16_t kTofTimingBudgetMs = 0;   // 0 = Adafruit/ST default, as the original (setTimingBudget unused)
constexpr uint32_t kTofMuxSettleUs = 0;   // TCA switch is immediate; the original 10 ms delay was for scanning

// ---------------------------------------------------------------- IMU (BNO085.cpp)
constexpr uint32_t kBnoReportUs = 20000;  // 50 Hz game rotation vector (no magnetometer)
constexpr uint32_t kBnoStallMs = 1500;    // no event for this long -> reset + re-init
constexpr uint32_t kBnoRetryMs = 2000;    // retry period while absent

// ---------------------------------------------------------------- link / safety
constexpr uint32_t kLinkTimeoutMs = 500;      // no valid frame for this long -> safe stop (LinkManager)
constexpr uint32_t kDriveCmdTimeoutMs = 300;  // CMD_DRIVE / CMD_WHEELS older than this -> zero velocity
constexpr uint32_t kWatchdogTimeoutMs = 2000; // WDOG1 hardware reset if loop() stalls (a BNO re-init blocks ~0.3 s)

// ---------------------------------------------------------------- telemetry
constexpr uint32_t kTelemFastMs = 10;     // 100 Hz
constexpr uint32_t kTelemSensorsMs = 20;  // 50 Hz
constexpr uint32_t kHealthMs = 200;       // 5 Hz

constexpr uint8_t kFwMajor = 3, kFwMinor = 0;

// ---------------------------------------------------------------- persisted block
struct Persisted {
    uint32_t magic;
    uint16_t version;
    ServoCalib servo[hw::kServos];
    WheelGains wheel[4];
    ServoPoses pose[hw::kServos];   // v2
    YawGains yaw;                   // v2
    uint32_t crc;   // CRC-32 of everything before it
};
// Version 1 (servo limits + wheel gains only): migrated on load so a firmware update keeps the calibration.
struct PersistedV1 {
    uint32_t magic;
    uint16_t version;
    ServoCalib servo[hw::kServos];
    WheelGains wheel[4];
    uint32_t crc;
};
constexpr uint32_t kPersistMagic = 0x4C415243;   // "LARC"
constexpr uint16_t kPersistVersion = 2;
constexpr YawGains kYawDefaults = {kYawKp, kYawKi, kYawKd, kOmegaMax};

inline uint32_t crc32(const uint8_t *p, uint32_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

inline void loadDefaults(Persisted &p) {
    p.magic = kPersistMagic;
    p.version = kPersistVersion;
    for (int i = 0; i < hw::kServos; i++) p.servo[i] = kServoDefaults[i];
    for (int i = 0; i < 4; i++) p.wheel[i] = kWheelDefaults[i];
    for (int i = 0; i < hw::kServos; i++) p.pose[i] = kServoPoses[i];
    p.yaw = kYawDefaults;
    p.crc = 0;
}

inline uint32_t persistedCrc(const Persisted &p) {
    return crc32(reinterpret_cast<const uint8_t *>(&p), (uint32_t)((const uint8_t *)&p.crc - (const uint8_t *)&p));
}

inline bool persistedValid(const Persisted &p) {
    return p.magic == kPersistMagic && p.version == kPersistVersion && p.crc == persistedCrc(p);
}

inline bool persistedV1Valid(const PersistedV1 &p) {
    const uint32_t n = (uint32_t)((const uint8_t *)&p.crc - (const uint8_t *)&p);
    return p.magic == kPersistMagic && p.version == 1 && p.crc == crc32(reinterpret_cast<const uint8_t *>(&p), n);
}

// v1 block -> current layout: its servo limits and wheel gains, default poses and yaw gains.
inline void migrateV1(const PersistedV1 &v1, Persisted &p) {
    loadDefaults(p);
    for (int i = 0; i < hw::kServos; i++) p.servo[i] = v1.servo[i];
    for (int i = 0; i < 4; i++) p.wheel[i] = v1.wheel[i];
}

}  // namespace cal
