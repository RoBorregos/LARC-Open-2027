"""Behavioural model of the Teensy firmware (firmware/, protocol v3 + v2), for tests and the WebUI mock backend.

It answers exactly like the firmware: link watchdog -> safe stop, e-stop, closed-loop wheel speed
(first-order), encoder ticks with the pins.h PPR, elevator with limit switches, servos by PCA9685
channel, ToF / IR / BNO085 / battery telemetry, test commands with ACKs, v2 actuator frames.
It does not try to be a physics sim (the MuJoCo world is); it lets the bridge, the WebUI component
tests and the e2e script run without a Teensy.

    emu = TeensyEmulator();  emu.write(frame_bytes);  emu.tick(0.01);  data = emu.read()
"""
from __future__ import annotations

import math
import struct

import numpy as np

from . import kinematics as K
from . import protocol as P

LINK_TIMEOUT_S = 0.5           # firmware kLinkTimeoutMs (LinkManager 500 ms)
WHEEL_TAU_S = 0.08
ELEVATOR_TRAVEL_S = 9.0
FW_VERSION = (3, 0)


class TeensyEmulator:
    def __init__(self, cfg: K.OmniConfig | None = None, tof_m=(0.80, 0.82, 1.5, 1.6)):
        self.cfg = cfg or K.OmniConfig()
        self.parser = P.FrameParser()
        self.seq = P.Sequencer()
        self.out = bytearray()
        self.t = 0.0
        self.last_rx = -1e9
        self.estop = False
        self.rpm_target = np.zeros(4)
        self.rpm = np.zeros(4)
        self.ticks = np.zeros(4)
        self.pwm_test = None              # (motor, pwm, until)
        self.yaw = 0.0
        self.elev = 0.0                   # 0 bottom .. 1 top
        self.elev_cmd = P.ELEV_STOP
        self.elev_test = None             # (pwm, until)
        self.servo_us = {ch: 1500 for ch in P.SERVO_CHANNELS.values()}
        self.servo_state = {"intake_upper": 0, "intake_lower": 0, "separator": 0, "benefit1": 0, "benefit2": 0}
        self.tof = dict(zip(P.TOF_ORDER, tof_m))
        self.gains = [[0.9, 2.5, 0.0, 1.0] for _ in range(4)]
        self.poses = {sid: None for sid in P.SERVO_IDS.values()}    # deg overrides set by servo_pose_set
        self.yaw_gains = [1.2, 0.002, 0.04, 0.25]                   # firmware cal::kYaw*, kOmegaMax
        self.bno_resets = 0
        self.bno_state = "ok"
        self.bad_crc_seen = 0
        self.next_fast = self.next_sensors = self.next_health = 0.0
        self.log = []

    # ------------------------------------------------------------------ io
    def write(self, data: bytes):
        for f in self.parser.feed(data):
            self.last_rx = self.t
            self._handle(f)

    def read(self) -> bytes:
        b = bytes(self.out)
        self.out.clear()
        return b

    def _send(self, mtype, payload):
        self.out += P.v3_frame(self.seq.next(), mtype, payload)

    def _ack(self, f, result=P.ACK_OK):
        self._send(P.ACK, bytes([f.mtype, f.seq, result]))

    @property
    def link_up(self):
        return self.t - self.last_rx < LINK_TIMEOUT_S

    # ------------------------------------------------------------------ commands
    def _handle(self, f: P.Frame):
        if f.version == P.V2:
            d = P.v2_decode(f.mtype, f.payload[0], f.status)
            if f.mtype == P.PHASE_BEANS:
                self.servo_state.update(intake_upper=int(d["intake_upper"]), intake_lower=int(d["intake_lower"]),
                                        separator={"neutral": 0, "left": 1, "right": 2}[d["separator"]])
            elif f.mtype == P.PHASE_BENEFITS:
                self.servo_state.update(benefit1=int(d["benefit1"]), benefit2=int(d["benefit2"]))
            elif f.mtype == P.PHASE_HALT:
                self.rpm_target[:] = 0
            return
        p = f.payload
        # same validation as firmware/include/CommandHandler.h: a malformed known command is BAD_ARGS
        expected_len = {P.ESTOP: 1, P.HEARTBEAT: 5, P.CMD_DRIVE: 7, P.CMD_WHEELS: 8, P.CMD_ACT: 4}
        if f.mtype in expected_len and len(p) != expected_len[f.mtype]:
            return self._ack(f, P.ACK_BAD_ARGS)
        if f.mtype == P.ESTOP:
            self.estop = bool(p[0])
            if self.estop:
                self.rpm_target[:] = 0
            self._ack(f)
        elif f.mtype == P.HEARTBEAT:
            pass
        elif f.mtype == P.CMD_DRIVE:
            vx, vy, wz, flags = struct.unpack("<hhhB", p)
            if flags & ~(P.DRIVE_FLAG_HEADING_HOLD | P.DRIVE_FLAG_OPEN_LOOP):
                return self._ack(f, P.ACK_BAD_ARGS)
            if not self.estop:
                self.rpm_target = K.inverse(vx / 1000, vy / 1000, wz / 1000, self.cfg)
        elif f.mtype == P.CMD_WHEELS:
            if not self.estop:
                self.rpm_target = np.array(struct.unpack("<4h", p), float) / 10
        elif f.mtype == P.CMD_ACT:
            el, intakes, sep, doors = p
            if el > P.ELEV_DOWN or intakes > 3 or sep > 2 or doors > 3:
                return self._ack(f, P.ACK_BAD_ARGS)
            self.elev_cmd = el
            self.servo_state.update(intake_upper=intakes & 1, intake_lower=(intakes >> 1) & 1,
                                    separator=sep, benefit1=doors & 1, benefit2=(doors >> 1) & 1)
        elif f.mtype == P.TEST:
            if not p:
                return self._ack(f, P.ACK_BAD_ARGS)
            self._test(f)
        else:
            self._ack(f, P.ACK_UNKNOWN)

    def _test(self, f):
        tid, a = f.payload[0], f.payload[1:]
        try:
            if self.estop and tid in (P.T_MOTOR_PWM, P.T_MOTOR_RPM, P.T_ELEVATOR):
                return self._ack(f, P.ACK_ESTOP)
            if tid == P.T_MOTOR_PWM:
                m, pwm, ms = struct.unpack("<BhH", a)
                if m > 3 or abs(pwm) > 255:
                    return self._ack(f, P.ACK_BAD_ARGS)
                self.pwm_test = (m, pwm, self.t + ms / 1000)
            elif tid == P.T_MOTOR_RPM:
                m, rpm10, ms = struct.unpack("<BhH", a)
                if m > 3:
                    return self._ack(f, P.ACK_BAD_ARGS)
                self.rpm_target[:] = 0
                self.rpm_target[m] = rpm10 / 10
                self.pwm_test = (m, None, self.t + ms / 1000)
            elif tid == P.T_SERVO_US:
                ch, us = struct.unpack("<BH", a)
                if ch not in self.servo_us or not 400 <= us <= 2600:
                    return self._ack(f, P.ACK_BAD_ARGS)
                self.servo_us[ch] = us
            elif tid == P.T_SERVO_DEG:
                ch, d10 = struct.unpack("<BH", a)
                if ch not in self.servo_us:
                    return self._ack(f, P.ACK_BAD_ARGS)
                self.servo_us[ch] = int(500 + 2000 * min(d10 / 10, 180) / 180)
            elif tid == P.T_SERVO_POSE:
                sid, pose = struct.unpack("<BB", a)
                name = {v: k for k, v in P.SERVO_IDS.items()}[sid]
                if pose > (2 if name == "separator" else 1):
                    return self._ack(f, P.ACK_BAD_ARGS)
                self.servo_state[name] = pose
            elif tid == P.T_SERVO_LIMITS:
                struct.unpack("<BHHhh", a)
            elif tid == P.T_ELEVATOR:
                pwm, ms = struct.unpack("<hH", a)
                self.elev_test = (pwm, self.t + ms / 1000)
            elif tid == P.T_ENC_ZERO:
                self.ticks[:] = 0
            elif tid == P.T_BNO_RESET:
                self.bno_resets += 1
                self.bno_state = "recovered"
                self.yaw = 0.0
            elif tid == P.T_WHEEL_GAINS:
                w, kp, ki, kd, kff = struct.unpack("<Bffff", a)
                if w > 3 and w != 255:
                    return self._ack(f, P.ACK_BAD_ARGS)
                for i in (range(4) if w == 255 else [w]):
                    self.gains[i] = [kp, ki, kd, kff]
            elif tid == P.T_SERVO_POSE_SET:
                sid, pose, d10 = struct.unpack("<BBH", a)
                if sid > 4 or pose > (2 if sid == P.SERVO_IDS["separator"] else 1) or d10 > 1800:
                    return self._ack(f, P.ACK_BAD_ARGS)
                p = self.poses[sid] or [None, None, None]
                p[pose] = d10 / 10
                self.poses[sid] = p
            elif tid == P.T_YAW_GAINS:
                g = struct.unpack("<ffff", a)
                if not all(math.isfinite(v) and v >= 0 for v in g) or max(g[:3]) > 100 or g[3] > 1:
                    return self._ack(f, P.ACK_BAD_ARGS)
                self.yaw_gains = list(g)
            elif tid in (P.T_TOF_RESCAN, P.T_SAVE_CONFIG):
                pass
            else:
                return self._ack(f, P.ACK_UNKNOWN)
        except (struct.error, KeyError, IndexError):
            return self._ack(f, P.ACK_BAD_ARGS)
        self._ack(f)

    # ------------------------------------------------------------------ time
    def tick(self, dt: float):
        self.t += dt
        if not self.link_up or self.estop:               # watchdog: safe stop
            self.rpm_target[:] = 0
            self.pwm_test = None
            self.elev_cmd = P.ELEV_STOP
        target = self.rpm_target.copy()
        if self.pwm_test is not None:
            m, pwm, until = self.pwm_test
            if self.t >= until:
                self.pwm_test = None
                self.rpm_target[:] = 0
            elif pwm is not None:
                target[:] = 0
                target[m] = pwm / 255 * 150.0               # open loop: ~150 rpm at full PWM
        self.rpm += (target - self.rpm) * min(1.0, dt / WHEEL_TAU_S)
        self.ticks += self.rpm / 60 * np.asarray(self.cfg.ppr) * dt
        dist = self.rpm / 60 * math.pi * self.cfg.wheel_diameter * dt
        self.yaw += K.forward(dist, self.cfg)[2]
        rate = dt / ELEVATOR_TRAVEL_S
        if self.elev_test is not None:
            pwm, until = self.elev_test
            if self.t >= until:
                self.elev_test = None
            else:
                self.elev = min(1.0, max(0.0, self.elev + math.copysign(rate, pwm) * abs(pwm) / 255))
        elif self.elev_cmd == P.ELEV_UP:
            self.elev = min(1.0, self.elev + rate)
        elif self.elev_cmd == P.ELEV_DOWN:
            self.elev = max(0.0, self.elev - rate)
        if self.t >= self.next_fast:
            self.next_fast = self.t + 0.01
            yaw = (math.degrees(self.yaw) + 180) % 360 - 180
            flags = (1 if self.link_up else 0) | (2 if self.estop else 0)
            tf = P.TelemFast(int(self.t * 1000), tuple(int(v) for v in self.ticks), tuple(self.rpm), yaw, flags)
            self._send(P.TELEM_FAST, P.encode_telem_fast(tf))
        if self.t >= self.next_sensors:
            self.next_sensors = self.t + 0.02
            st = P.TelemSensors(dict(self.tof), (0, 0, 0, 0),
                                {n: (self.tof.get(n, 9) or 9) < 0.08 for n in P.IR_ORDER},
                                self.elev >= 1.0, self.elev <= 0.0, self._elev_state(), 11.9)
            self._send(P.TELEM_SENSORS, P.encode_telem_sensors(st))
        if self.t >= self.next_health:
            self.next_health = self.t + 0.2
            h = P.Health(int(self.t * 1000), "power_on", self.bno_state, self.bno_resets, 0x0F, True, self.link_up,
                         self.estop, 420, self.parser.errors["crc"], 0, f"{FW_VERSION[0]}.{FW_VERSION[1]}")
            self._send(P.HEALTH, P.encode_health(h))

    def _elev_state(self):
        if self.elev >= 1.0:
            return "up"
        if self.elev <= 0.0:
            return "down"
        if self.elev_cmd == P.ELEV_UP:
            return "moving_up"
        if self.elev_cmd == P.ELEV_DOWN:
            return "moving_down"
        return "unknown"
