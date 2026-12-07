#include "Robot.h"

#include <EEPROM.h>

#include "ServoMath.h"

namespace {
constexpr int kEepromAddr = 0;
constexpr float kWzHoldEps = 0.01f;     // |wz| below this (rad/s) = "no rotation asked": heading hold latches
constexpr uint32_t kIrPeriodMs = 10;    // the rear IR go through the mux (2 x 50 us settle)
constexpr uint32_t kRpmMeasureUs = 20000;

int clampPwm(float v) { return (int)(v > 255.0f ? 255.0f : (v < -255.0f ? -255.0f : v)); }
}  // namespace

Robot::Robot()
    : motors_{DCMotor(hw::kMotor[0]), DCMotor(hw::kMotor[1]), DCMotor(hw::kMotor[2]), DCMotor(hw::kMotor[3])},
      tca_(hw::kTcaAddress, Wire),
      pca_(hw::kPcaAddress, tca_, hw::kPcaTcaChannel),
      tof_(tca_) {
    cal::loadDefaults(cfg_);
}

// ---------------------------------------------------------------- setup
void Robot::loadConfig() {
    cal::Persisted p;
    EEPROM.get(kEepromAddr, p);
    if (cal::persistedValid(p)) {
        cfg_ = p;
        return;
    }
    cal::PersistedV1 v1;
    EEPROM.get(kEepromAddr, v1);
    if (cal::persistedV1Valid(v1)) cal::migrateV1(v1, cfg_);   // kept until the next save_config rewrites it
    else cal::loadDefaults(cfg_);
}

void Robot::applyGains() {
    for (int i = 0; i < 4; i++) wsc_[i].setGains(cfg_.wheel[i]);
    yawHold_.setGains(cfg_.yaw);
}

void Robot::begin(uint8_t resetCause) {
    resetCause_ = resetCause;
    analogWriteResolution(8);   // the original firmware's 0..255 PWM
    for (auto &m : motors_) m.begin();
    elev_.begin();
    ir_.begin();
    loadConfig();
    applyGains();

    Wire.begin();               // SDA 18 / SCL 19, default 100 kHz as the original
    tca_.begin();
    pca_.begin(cal::kServoPwmHz, cal::kPcaOscHz);
    for (uint8_t s = 0; s < hw::kServos; s++) setPose(s, 0, true);   // home / closed / neutral
    tof_.begin();
    imu_.begin();

    const uint32_t us = micros();
    resetWheelLoops(us);
    lastRpmUs_ = us;
    for (int i = 0; i < 4; i++) lastTicks_[i] = motors_[i].count();
}

// ---------------------------------------------------------------- servos
void Robot::writeServoDeg(uint8_t s, uint16_t deg10) {
    pca_.writeUs(cfg_.servo[s].channel, servo::degToUs(cfg_.servo[s], deg10));
}

void Robot::setPose(uint8_t s, uint8_t pose, bool force) {
    if (s >= hw::kServos) return;
    const cal::ServoPoses &p = cfg_.pose[s];
    if (pose >= p.count) pose = 0;
    if (!force && poseValid_[s] && pose_[s] == pose) return;   // streamed at 20+ Hz: only write on change
    pose_[s] = pose;
    poseValid_[s] = true;
    writeServoDeg(s, p.deg10[pose]);
}

// ---------------------------------------------------------------- safety
void Robot::safeStop() {
    for (auto &m : motors_) m.stop();
    elev_.stop();
    mode_ = Mode::IDLE;
    vx_ = vy_ = wz_ = 0.0f;
    driveFlags_ = 0;
    yawHold_.disengage();
    headingHoldActive_ = false;
    closedLoopActive_ = false;
}

void Robot::onEstop(bool engage) {
    estop_ = engage;
    if (engage) safeStop();
}

void Robot::onHeartbeat(uint8_t, uint32_t) {}   // any valid frame already refreshed the link (noteRx)

// ---------------------------------------------------------------- streamed commands
void Robot::onDrive(float vx, float vy, float wz, uint8_t flags) {
    if (estop_) return;
    if (mode_ == Mode::TEST_PWM || mode_ == Mode::TEST_RPM) return;   // a running test owns the wheels
    vx_ = vx;
    vy_ = vy;
    wz_ = wz;
    driveFlags_ = flags;
    lastDriveMs_ = millis();
    mode_ = Mode::TWIST;
}

void Robot::onWheels(const float rpmPhys[4]) {
    if (estop_) return;
    if (mode_ == Mode::TEST_PWM || mode_ == Mode::TEST_RPM) return;
    for (int i = 0; i < 4; i++) wheelRpmPhys_[i] = rpmPhys[i];
    driveFlags_ = 0;
    lastDriveMs_ = millis();
    mode_ = Mode::WHEELS;
}

void Robot::onAct(uint8_t elevator, uint8_t intakes, uint8_t separator, uint8_t doors) {
    if (!estop_) elev_.command(elevator, millis());
    setPose(hw::INTAKE_UPPER, intakes & 1);
    setPose(hw::INTAKE_LOWER, (intakes >> 1) & 1);
    setPose(hw::SEPARATOR, separator);            // SEP_NEUTRAL/LEFT/RIGHT = pose 0/1/2
    setPose(hw::BENEFIT1, doors & 1);
    setPose(hw::BENEFIT2, (doors >> 1) & 1);
}

// v2 = the original Orin -> Teensy frame: servo states only (the original state machine drove the robot).
void Robot::onV2(uint8_t phase, uint8_t payload, uint8_t) {
    switch (phase) {
        case proto::PHASE_BEANS: {
            setPose(hw::INTAKE_UPPER, payload & 0x01);
            setPose(hw::INTAKE_LOWER, (payload >> 1) & 0x01);
            const uint8_t sep = (payload >> 2) & 0x03;
            setPose(hw::SEPARATOR, sep == proto::SEP_INVALID ? proto::SEP_NEUTRAL : sep);
            break;
        }
        case proto::PHASE_BENEFITS:
            setPose(hw::BENEFIT1, payload & 0x01);
            setPose(hw::BENEFIT2, (payload >> 1) & 0x01);
            break;
        case proto::PHASE_HALT:
            vx_ = vy_ = wz_ = 0.0f;
            for (float &r : wheelRpmPhys_) r = 0.0f;
            elev_.command(proto::ELEV_STOP, millis());
            break;
        default: break;
    }
}

// ---------------------------------------------------------------- tests / calibration
uint8_t Robot::testMotorPwm(uint8_t motor, int16_t pwm, uint16_t ms) {
    for (auto &m : motors_) m.stop();
    mode_ = Mode::TEST_PWM;
    testMotor_ = motor;
    testPwm_ = pwm;
    testUntilMs_ = millis() + ms;
    closedLoopActive_ = false;
    return proto::ACK_OK;
}

uint8_t Robot::testMotorRpm(uint8_t motor, float rpmPhys, uint16_t ms) {
    for (auto &m : motors_) m.stop();
    mode_ = Mode::TEST_RPM;
    testMotor_ = motor;
    testRpmPhys_ = rpmPhys;
    testUntilMs_ = millis() + ms;
    closedLoopActive_ = false;   // driveWheels re-arms the controllers
    return proto::ACK_OK;
}

uint8_t Robot::testServoUs(uint8_t channel, uint16_t us) {
    if (!pca_.ok()) return proto::ACK_BUSY;
    const int s = servo::servoForChannel(cfg_.servo, channel);
    if (s >= 0) poseValid_[s] = false;   // next pose command rewrites it
    return pca_.writeUs(channel, us) ? proto::ACK_OK : proto::ACK_BUSY;
}

uint8_t Robot::testServoDeg(uint8_t channel, uint16_t deg10) {
    if (!pca_.ok()) return proto::ACK_BUSY;
    const int s = servo::servoForChannel(cfg_.servo, channel);
    uint16_t us;
    if (s >= 0) {
        us = servo::degToUs(cfg_.servo[s], deg10);   // clamped to the mechanical limits
        poseValid_[s] = false;
    } else {
        const cal::ServoCalib generic = {channel, 500, 2500, 0, 1800};
        us = servo::degToUs(generic, deg10);
    }
    return pca_.writeUs(channel, us) ? proto::ACK_OK : proto::ACK_BUSY;
}

uint8_t Robot::testServoPose(uint8_t servoId, uint8_t pose) {
    if (!pca_.ok()) return proto::ACK_BUSY;
    setPose(servoId, pose, true);
    return proto::ACK_OK;
}

uint8_t Robot::testServoLimits(uint8_t channel, uint16_t minUs, uint16_t maxUs, uint16_t minDeg10,
                               uint16_t maxDeg10) {
    const int s = servo::servoForChannel(cfg_.servo, channel);
    if (s < 0) return proto::ACK_BAD_ARGS;   // only the five robot servos have limits
    cfg_.servo[s].minUs = minUs;
    cfg_.servo[s].maxUs = maxUs;
    cfg_.servo[s].minDeg10 = minDeg10;
    cfg_.servo[s].maxDeg10 = maxDeg10;
    if (poseValid_[s]) setPose((uint8_t)s, pose_[s], true);   // re-apply the current pose with the new limits
    return proto::ACK_OK;
}

uint8_t Robot::testElevator(int16_t pwm, uint16_t ms) {
    elev_.test(pwm, ms, millis());
    return proto::ACK_OK;
}

uint8_t Robot::testTofRescan() {
    tof_.requestRescan();
    return proto::ACK_OK;
}

uint8_t Robot::testBnoReset() {
    imu_.requestReset();
    yawHold_.disengage();   // the yaw is re-anchored; re-latch the heading afterwards
    return proto::ACK_OK;
}

uint8_t Robot::testEncZero() {
    for (int i = 0; i < 4; i++) {
        motors_[i].zero();
        wsc_[i].rebaseTicks(0);
        lastTicks_[i] = 0;
    }
    return proto::ACK_OK;
}

uint8_t Robot::testWheelGains(uint8_t wheel, float kp, float ki, float kd, float kff) {
    for (uint8_t i = 0; i < 4; i++) {
        if (wheel != 255 && wheel != i) continue;
        cfg_.wheel[i].kp = kp;
        cfg_.wheel[i].ki = ki;
        cfg_.wheel[i].kd = kd;
        cfg_.wheel[i].ffSlope = kff;   // calibration.yaml ff_slope; ffOffset / ppr / iMax keep their values
    }
    applyGains();
    return proto::ACK_OK;
}

uint8_t Robot::testServoPoseSet(uint8_t s, uint8_t pose, uint16_t deg10) {
    if (s >= hw::kServos || pose >= cal::kServoPoses[s].count) return proto::ACK_BAD_ARGS;
    cfg_.pose[s].deg10[pose] = deg10;                                // clamped to the limits when written
    if (poseValid_[s] && pose_[s] == pose) setPose(s, pose, true);   // the servo sits in that pose: move it
    return proto::ACK_OK;
}

uint8_t Robot::testYawGains(float kp, float ki, float kd, float omegaMax) {
    cfg_.yaw = {kp, ki, kd, omegaMax};
    yawHold_.setGains(cfg_.yaw);
    return proto::ACK_OK;
}

uint8_t Robot::testSaveConfig() {
    if (mode_ != Mode::IDLE) return proto::ACK_BUSY;   // EEPROM writes stall the loop: only while stopped
    cfg_.magic = cal::kPersistMagic;
    cfg_.version = cal::kPersistVersion;
    cfg_.crc = cal::persistedCrc(cfg_);
    EEPROM.put(kEepromAddr, cfg_);
    cal::Persisted check;
    EEPROM.get(kEepromAddr, check);
    return cal::persistedValid(check) ? proto::ACK_OK : proto::ACK_BUSY;
}

// ---------------------------------------------------------------- control loop
void Robot::resetWheelLoops(uint32_t nowUs) {
    for (int i = 0; i < 4; i++) wsc_[i].reset(motors_[i].count(), nowUs);
    lastWheelMs_ = millis();
}

void Robot::measureRpm(uint32_t nowUs) {
    const uint32_t dtUs = nowUs - lastRpmUs_;
    if (dtUs < kRpmMeasureUs) return;
    lastRpmUs_ = nowUs;
    const float dtMin = dtUs * 1e-6f / 60.0f;
    for (int i = 0; i < 4; i++) {
        const long c = motors_[i].count();
        const float raw = (float)(c - lastTicks_[i]) / hw::kOdomPpr[i] / dtMin;   // physical, signed
        lastTicks_[i] = c;
        // telemetry rpm: light EMA at 50 Hz (the wheel PID keeps its own alpha-0.2 filter at 20 Hz)
        rpmPhys_[i] += 0.5f * (raw - rpmPhys_[i]);
    }
}

void Robot::driveWheels(uint32_t nowMs, uint32_t nowUs, const float ctrl[4], bool closedLoop) {
    if (closedLoop) {
        if (!closedLoopActive_) {
            resetWheelLoops(nowUs);
            closedLoopActive_ = true;
        }
        if (nowMs - lastWheelMs_ < cal::kWheelTsMs) return;
        lastWheelMs_ = nowMs;
        for (int i = 0; i < 4; i++) motors_[i].move(wsc_[i].update(ctrl[i], motors_[i].count(), nowUs));
    } else {
        closedLoopActive_ = false;
        // OmniMotors::setWheelCmd: normalized command (ctrl / kMaxWheelRpm) * 255
        for (int i = 0; i < 4; i++) motors_[i].move(clampPwm(ctrl[i] / cal::kMaxWheelRpm * 255.0f));
    }
}

void Robot::update(uint32_t nowMs, uint32_t nowUs) {
    // ---- sensors (each one bounded to one short transaction per call)
    imu_.update(nowMs);
    tof_.update(nowMs);
    if (nowMs - lastIrMs_ >= kIrPeriodMs) {
        lastIrMs_ = nowMs;
        irBits_ = ir_.read();
    }
    measureRpm(nowUs);

    // ---- link watchdog
    const bool link = linkUp(nowMs);
    if (!link && wasLinkUp_) safeStop();
    wasLinkUp_ = link;
    const bool allowMotion = link && !estop_;
    elev_.update(nowMs, allowMotion);
    if (!allowMotion) {
        if (mode_ != Mode::IDLE) safeStop();
        return;
    }

    // ---- wheels
    float ctrl[4] = {0, 0, 0, 0};
    switch (mode_) {
        case Mode::IDLE:
            if (closedLoopActive_ || motors_[0].lastPwm() || motors_[1].lastPwm() || motors_[2].lastPwm() ||
                motors_[3].lastPwm())
                for (auto &m : motors_) m.stop();
            closedLoopActive_ = false;
            return;

        case Mode::TEST_PWM:
            if ((int32_t)(nowMs - testUntilMs_) >= 0) { safeStop(); return; }
            for (uint8_t i = 0; i < 4; i++) motors_[i].move(i == testMotor_ ? testPwm_ : 0);
            return;

        case Mode::TEST_RPM:
            if ((int32_t)(nowMs - testUntilMs_) >= 0) { safeStop(); return; }
            ctrl[testMotor_] = kin::physToCtrl(testRpmPhys_, hw::kOdomPpr[testMotor_], cfg_.wheel[testMotor_].ppr);
            kin::scaleToMax(ctrl, cal::kMaxWheelRpm);
            driveWheels(nowMs, nowUs, ctrl, true);
            return;

        case Mode::WHEELS:
        case Mode::TWIST: {
            if (nowMs - lastDriveMs_ > cal::kDriveCmdTimeoutMs) {   // stale command: stop, stay armed
                for (auto &m : motors_) m.stop();
                mode_ = Mode::IDLE;
                yawHold_.disengage();
                headingHoldActive_ = false;
                closedLoopActive_ = false;
                return;
            }
            float phys[4];
            if (mode_ == Mode::WHEELS) {
                for (int i = 0; i < 4; i++) phys[i] = wheelRpmPhys_[i];
            } else {
                kin::inverseRpm(geom_, vx_, vy_, wz_, phys);
            }
            // BNO heading hold (backup when the Jetson pose is lost): hold the heading while no rotation is asked
            float omega = 0.0f;
            const bool openLoop = driveFlags_ & proto::DRIVE_FLAG_OPEN_LOOP;
            const float yawNow = imu_.yawRad();
            if (mode_ == Mode::TWIST && (driveFlags_ & proto::DRIVE_FLAG_HEADING_HOLD) && imu_.ok() &&
                fabsf(wz_) < kWzHoldEps) {
                if (!yawHold_.engaged()) yawHold_.engage(yawNow, yawNow, nowMs);
                omega = yawHold_.update(yawNow, nowMs, !openLoop);
                headingHoldActive_ = true;
            } else {
                yawHold_.disengage();
                yawHold_.update(yawNow, nowMs, !openLoop);   // keeps the yaw-rate estimate fresh
                headingHoldActive_ = false;
            }
            for (int i = 0; i < 4; i++)
                ctrl[i] = kin::physToCtrl(phys[i], hw::kOdomPpr[i], cfg_.wheel[i].ppr) - omega * cal::kMaxWheelRpm;
            kin::scaleToMax(ctrl, cal::kMaxWheelRpm);
            driveWheels(nowMs, nowUs, ctrl, !openLoop);
            return;
        }
    }
}

// ---------------------------------------------------------------- telemetry
void Robot::fillFast(proto::TelemFast &t, uint32_t nowMs) {
    t.ms = nowMs;
    for (int i = 0; i < 4; i++) {
        t.ticks[i] = (int32_t)motors_[i].count();
        float r = rpmPhys_[i] * 10.0f;
        r = r > 32767.0f ? 32767.0f : (r < -32767.0f ? -32767.0f : r);
        t.rpm10[i] = (int16_t)lroundf(r);
    }
    t.yawCdeg = (int16_t)lroundf(yaw::wrapPi(imu_.yawRad()) * (18000.0f / PI));
    uint8_t f = 0;
    if (linkUp(nowMs)) f |= proto::TF_LINK_UP;
    if (estop_) f |= proto::TF_ESTOP;
    if (headingHoldActive_) f |= proto::TF_HEADING_HOLD;
    if (driveFlags_ & proto::DRIVE_FLAG_OPEN_LOOP) f |= proto::TF_OPEN_LOOP;
    if (imu_.ok()) f |= proto::TF_IMU_OK;
    t.flags = f;
}

void Robot::fillSensors(proto::TelemSensors &s) {
    for (uint8_t i = 0; i < hw::kTofCount; i++) {
        s.tofMm[i] = (tof_.okMask() & (1u << i)) ? tof_.mm(i) : TofArray::kNone;
        s.tofStatus[i] = tof_.status(i);
    }
    s.ir = irBits_;
    s.limits = (uint8_t)((elev_.topPressed() ? 1 : 0) | (elev_.bottomPressed() ? 2 : 0));
    s.elevator = elev_.state();
    s.batteryMv = 0;   // not wired (hw::kBatteryPin)
}

void Robot::fillHealth(proto::Health &h, uint32_t nowMs, uint16_t loopUsMax, uint16_t rxBadCrc) {
    h.uptimeMs = nowMs;
    h.resetCause = resetCause_;
    h.bnoState = imu_.state();
    h.bnoResets = imu_.resets();
    h.tofOkMask = tof_.okMask();
    h.pcaOk = pca_.ok() ? 1 : 0;
    h.linkUp = linkUp(nowMs) ? 1 : 0;
    h.estop = estop_ ? 1 : 0;
    h.loopUsMax = loopUsMax;
    h.rxBadCrc = rxBadCrc;
    h.brownouts = imu_.brownouts();
    h.fwMajor = cal::kFwMajor;
    h.fwMinor = cal::kFwMinor;
}
