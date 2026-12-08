// The whole robot as seen from the link: owns every driver, runs the control loops and implements the
// command set (CommandSink). main.cpp only moves bytes between USB serial, the parser and this class.
//
// Safety rules (same as larc_core.teensy_emulator, checked by the bridge tests):
//   * no valid frame for cal::kLinkTimeoutMs      -> link down: wheels + elevator stop, tests aborted
//   * CMD_DRIVE / CMD_WHEELS older than kDriveCmdTimeoutMs -> zero velocity (heading hold released)
//   * ESTOP(1) latches until ESTOP(0): same as link down, motor / elevator tests refused (ACK_ESTOP)
//   * servos keep their last pose in every case (opening a door or the intake on a fault would spill beans)
#pragma once
#include <Arduino.h>

#include "Calibration.h"
#include "CommandHandler.h"
#include "Drivers.h"
#include "Imu.h"
#include "Kinematics.h"
#include "Protocol.h"
#include "TofArray.h"
#include "WheelSpeedController.h"
#include "YawHold.h"

class Robot : public CommandSink {
public:
    Robot();
    void begin(uint8_t resetCause);
    void noteRx(uint32_t nowMs) { lastRxMs_ = nowMs; rxSeen_ = true; }
    void update(uint32_t nowMs, uint32_t nowUs);

    bool linkUp(uint32_t nowMs) const { return rxSeen_ && nowMs - lastRxMs_ < cal::kLinkTimeoutMs; }
    void fillFast(proto::TelemFast &t, uint32_t nowMs);
    void fillSensors(proto::TelemSensors &s);
    void fillHealth(proto::Health &h, uint32_t nowMs, uint16_t loopUsMax, uint16_t rxBadCrc);

    // ---- CommandSink
    bool estopped() const override { return estop_; }
    void onEstop(bool engage) override;
    void onHeartbeat(uint8_t status, uint32_t jetsonMs) override;
    void onDrive(float vx, float vy, float wz, uint8_t flags) override;
    void onWheels(const float rpmPhys[4]) override;
    void onAct(uint8_t elevator, uint8_t intakes, uint8_t separator, uint8_t doors) override;
    void onV2(uint8_t phase, uint8_t payload, uint8_t status) override;
    uint8_t testMotorPwm(uint8_t motor, int16_t pwm, uint16_t ms) override;
    uint8_t testMotorRpm(uint8_t motor, float rpmPhys, uint16_t ms) override;
    uint8_t testServoUs(uint8_t channel, uint16_t us) override;
    uint8_t testServoDeg(uint8_t channel, uint16_t deg10) override;
    uint8_t testServoPose(uint8_t servoId, uint8_t pose) override;
    uint8_t testServoLimits(uint8_t channel, uint16_t minUs, uint16_t maxUs, uint16_t minDeg10,
                            uint16_t maxDeg10) override;
    uint8_t testElevator(int16_t pwm, uint16_t ms) override;
    uint8_t testTofRescan() override;
    uint8_t testBnoReset() override;
    uint8_t testEncZero() override;
    uint8_t testWheelGains(uint8_t wheel, float kp, float ki, float kd, float kff) override;
    uint8_t testSaveConfig() override;
    uint8_t testServoPoseSet(uint8_t servoId, uint8_t pose, uint16_t deg10) override;
    uint8_t testYawGains(float kp, float ki, float kd, float omegaMax) override;

private:
    enum class Mode : uint8_t { IDLE, TWIST, WHEELS, TEST_PWM, TEST_RPM };

    void safeStop();                       // wheels coast, elevator off, tests + streamed commands cleared
    void setPose(uint8_t servo, uint8_t pose, bool force = false);
    void writeServoDeg(uint8_t servo, uint16_t deg10);
    void applyGains();
    void loadConfig();
    void measureRpm(uint32_t nowUs);
    void driveWheels(uint32_t nowMs, uint32_t nowUs, const float ctrl[4], bool closedLoop);
    void resetWheelLoops(uint32_t nowUs);

    DCMotor motors_[4];
    WheelSpeedController wsc_[4];
    Tca9548a tca_;
    Pca9685 pca_;
    ElevatorDrv elev_;
    IrSensors ir_;
    Imu imu_;
    TofArray tof_;
    yaw::YawHold yawHold_;
    kin::Geometry geom_;
    cal::Persisted cfg_;

    uint8_t resetCause_ = proto::RC_UNKNOWN;
    bool estop_ = false, rxSeen_ = false, wasLinkUp_ = false;
    uint32_t lastRxMs_ = 0;

    Mode mode_ = Mode::IDLE;
    float vx_ = 0, vy_ = 0, wz_ = 0;
    uint8_t driveFlags_ = 0;
    float wheelRpmPhys_[4] = {0};
    uint32_t lastDriveMs_ = 0;
    uint8_t testMotor_ = 0;
    int16_t testPwm_ = 0;
    float testRpmPhys_ = 0;
    uint32_t testUntilMs_ = 0;

    bool closedLoopActive_ = false;
    uint32_t lastWheelMs_ = 0;
    long lastTicks_[4] = {0};
    uint32_t lastRpmUs_ = 0;
    float rpmPhys_[4] = {0};

    uint8_t pose_[hw::kServos] = {0};
    bool poseValid_[hw::kServos] = {false};
    uint8_t irBits_ = 0;
    uint32_t lastIrMs_ = 0;
    bool headingHoldActive_ = false;
};
