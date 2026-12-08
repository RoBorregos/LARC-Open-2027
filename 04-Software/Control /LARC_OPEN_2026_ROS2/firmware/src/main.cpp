// LARC OPEN 2026 Coffee Collector, Teensy 4.1 low-level controller.
// USB serial <-> proto::FrameParser <-> cmd::handle <-> Robot. Telemetry 100 / 50 / 5 Hz.
// Hardware watchdog (WDOG1): a stalled loop() resets the board; the bridge sees reset_cause = watchdog.
#include <Arduino.h>

#include "Calibration.h"
#include "CommandHandler.h"
#include "Drivers.h"
#include "Protocol.h"
#include "Robot.h"

namespace {
Robot robot;
proto::FrameParser parser;
uint8_t txSeq = 0;
uint32_t nextFast = 0, nextSensors = 0, nextHealth = 0;
uint32_t loopUsMax = 0;
constexpr size_t kMaxRxPerLoop = 512;   // bounded so a flood cannot starve the control loop

// Drops the frame instead of blocking when the host is not reading (Teensy USB write would wait).
void send(uint8_t type, const uint8_t *payload, uint8_t len) {
    uint8_t buf[proto::V3_OVERHEAD + proto::V3_MAX_PAYLOAD];
    const size_t n = proto::encodeV3(buf, txSeq, type, payload, len);
    if (n == 0 || Serial.availableForWrite() < (int)n) return;
    Serial.write(buf, n);
    txSeq++;
}

void sendAck(const proto::Frame &f, uint8_t result) {
    const uint8_t p[3] = {f.type, f.seq, result};
    send(proto::ACK, p, 3);
}
}  // namespace

void setup() {
    const uint8_t cause = sys::readResetCause();
    Serial.begin(115200);   // USB CDC: the baud rate is ignored
    robot.begin(cause);
    sys::watchdogBegin(cal::kWatchdogTimeoutMs);
    const uint32_t now = millis();
    nextFast = now;
    nextSensors = now;
    nextHealth = now;
}

void loop() {
    const uint32_t t0 = micros();

    // ---- downlink
    size_t budget = kMaxRxPerLoop;
    while (budget-- && Serial.available() > 0) {
        const uint8_t b = (uint8_t)Serial.read();
        parser.feed(b, [](const proto::Frame &f) {
            robot.noteRx(millis());
            const uint8_t r = cmd::handle(f, robot);
            if (r != proto::NO_ACK && f.version == proto::V3) sendAck(f, r);
        });
    }

    // ---- control
    const uint32_t nowMs = millis();
    robot.update(nowMs, micros());

    // ---- uplink
    uint8_t p[proto::V3_MAX_PAYLOAD];
    if ((int32_t)(nowMs - nextFast) >= 0) {
        nextFast += cal::kTelemFastMs;
        if ((int32_t)(nowMs - nextFast) > 0) nextFast = nowMs + cal::kTelemFastMs;   // no burst after a stall
        proto::TelemFast t;
        robot.fillFast(t, nowMs);
        send(proto::TELEM_FAST, p, proto::pack(t, p));
    }
    if ((int32_t)(nowMs - nextSensors) >= 0) {
        nextSensors += cal::kTelemSensorsMs;
        if ((int32_t)(nowMs - nextSensors) > 0) nextSensors = nowMs + cal::kTelemSensorsMs;
        proto::TelemSensors s;
        robot.fillSensors(s);
        send(proto::TELEM_SENSORS, p, proto::pack(s, p));
    }
    if ((int32_t)(nowMs - nextHealth) >= 0) {
        nextHealth = nowMs + cal::kHealthMs;
        proto::Health h;
        const uint32_t crcErr = parser.errCrc;
        robot.fillHealth(h, nowMs, (uint16_t)(loopUsMax > 65535 ? 65535 : loopUsMax),
                         (uint16_t)(crcErr > 65535 ? 65535 : crcErr));
        send(proto::HEALTH, p, proto::pack(h, p));
        loopUsMax = 0;   // max over the last health period
    }

    sys::watchdogFeed();
    const uint32_t dt = micros() - t0;
    if (dt > loopUsMax) loopUsMax = dt;
}
