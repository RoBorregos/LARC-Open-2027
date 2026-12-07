"""Jetson <-> Teensy 4.1 serial protocol (USB CDC, 921600 baud nominal; CDC ignores baud).

v2 (unchanged, lib/Vision/VisionProtocol.*): 8-byte actuator frames from the original robot,
    AA 55 | VER=02 | SEQ | PHASE | PAYLOAD | STATUS | CRC8
kept bit-exact so the new firmware still accepts the old Orin vision node.

v3 (new): variable length, typed, both directions,
    AA 55 | VER=03 | SEQ | TYPE | LEN | PAYLOAD[LEN] | CRC8
CRC-8 poly 0x07, init 0x00, MSB first, no reflection / final XOR (same as v2), over
VER..PAYLOAD. Little-endian payload fields. LEN <= 64.

firmware/include/Protocol.h mirrors every constant here; tests/test_protocol.py and the
firmware native test check both against the same golden frames (docs/PROTOCOL.md).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import struct
from typing import Optional

SOF1, SOF2 = 0xAA, 0x55
V2, V3 = 0x02, 0x03
V2_LEN = 8
V3_MAX_PAYLOAD = 64

# ---------------------------------------------------------------- v2 (original)
PHASE_IDLE, PHASE_BEANS, PHASE_BENEFITS, PHASE_HALT = 0, 1, 2, 3
SEP_NEUTRAL, SEP_LEFT, SEP_RIGHT, SEP_INVALID = 0, 1, 2, 3
SEP_CODE = {"neutral": SEP_NEUTRAL, "left": SEP_LEFT, "right": SEP_RIGHT}
SEP_NAME = {v: k for k, v in SEP_CODE.items()}
ST_MAIN_FAULT, ST_SEP_FAULT, ST_BEN_FAULT, ST_CAM_FAULT = 0x01, 0x02, 0x04, 0x08
ST_BEANS_RUNNING, ST_BENEFITS_RUNNING, ST_ORIN_READY, ST_RESERVED = 0x10, 0x20, 0x40, 0x80

# ---------------------------------------------------------------- v3 message types
CMD_DRIVE = 0x10        # int16 vx mm/s, int16 vy mm/s, int16 wz mrad/s, uint8 flags
CMD_ACT = 0x11          # uint8 elevator, uint8 intakes, uint8 separator, uint8 doors
HEARTBEAT = 0x12        # uint8 status (v2 STATUS bits), uint32 jetson ms
ESTOP = 0x13            # uint8 engage (1) / release (0)
CMD_WHEELS = 0x14       # int16 rpm x10 [4]  (direct wheel targets, tests)
TEST = 0x20             # uint8 test id + args (below)
TELEM_FAST = 0x80       # 100 Hz: uint32 ms, int32 ticks[4], int16 rpm x10 [4], int16 bno yaw cdeg, uint8 flags
TELEM_SENSORS = 0x81    # 50 Hz: uint16 tof mm[4], uint8 tof status[4], uint8 ir, uint8 limits, uint8 elevator,
#                         uint16 battery mV
HEALTH = 0x82           # 5 Hz: see HEALTH_FMT
ACK = 0x83              # uint8 type, uint8 seq, uint8 result
LOG = 0x84              # utf-8 text

DRIVE_FLAG_HEADING_HOLD = 0x01   # BNO085 heading hold on the Teensy (backup when the Jetson yaw is lost)
DRIVE_FLAG_OPEN_LOOP = 0x02      # bypass the wheel PID (PWM ~ rpm), for tests

ELEV_STOP, ELEV_UP, ELEV_DOWN = 0, 1, 2
ELEV_CODE = {None: ELEV_STOP, "stop": ELEV_STOP, "up": ELEV_UP, "down": ELEV_DOWN}
ELEV_STATE = {0: "unknown", 1: "up", 2: "down", 3: "moving_up", 4: "moving_down", 5: "fault"}

# TEST ids
T_MOTOR_PWM = 0x01       # uint8 motor, int16 pwm, uint16 ms
T_MOTOR_RPM = 0x02       # uint8 motor, int16 rpm x10, uint16 ms
T_SERVO_US = 0x03        # uint8 channel, uint16 us
T_SERVO_DEG = 0x04       # uint8 channel, uint16 deg x10
T_ELEVATOR = 0x05        # int16 pwm (+ = up), uint16 ms (stops at the limit switches)
T_TOF_RESCAN = 0x06
T_BNO_RESET = 0x07       # pulses BNO RST when wired, else soft reset
T_ENC_ZERO = 0x08
T_SERVO_LIMITS = 0x09    # uint8 channel, uint16 min us, uint16 max us, int16 min deg x10, int16 max deg x10
T_WHEEL_GAINS = 0x0A     # uint8 wheel, float kp, ki, kd, kff
T_SAVE_CONFIG = 0x0B     # EEPROM
T_SERVO_POSE = 0x0C      # uint8 servo id (SERVO_IDS), uint8 pose id (0 home/closed/neutral, 1 deploy/open/left, 2 right)
T_SERVO_POSE_SET = 0x0D  # uint8 servo id, uint8 pose id, uint16 deg x10: redefine a pose (save_config persists it)
T_YAW_GAINS = 0x0E       # float kp, ki, kd, omega_max: firmware heading-hold PID (save_config persists it)

SERVO_IDS = {"intake_upper": 0, "intake_lower": 1, "separator": 2, "benefit1": 3, "benefit2": 4}
# pose id order per servo (firmware cal::kServoPoses; calibration.yaml servos.<name>.poses keys)
SERVO_POSES = {"intake_upper": ("home", "deploy"), "intake_lower": ("home", "deploy"),
               "separator": ("neutral", "left", "right"), "benefit1": ("closed", "open"), "benefit2": ("closed", "open")}
# PCA9685 channels (pins.h): IntakeUpper 6, IntakeLower 4, Separator 3, Benefit1 1, Benefit2 2
SERVO_CHANNELS = {"intake_upper": 6, "intake_lower": 4, "separator": 3, "benefit1": 1, "benefit2": 2}

ACK_OK, ACK_BAD_ARGS, ACK_BUSY, ACK_ESTOP, ACK_UNKNOWN = 0, 1, 2, 3, 4

TELEM_FAST_FMT = "<I4i4hhB"
TELEM_SENSORS_FMT = "<4H4BBBBH"
HEALTH_FMT = "<IBBHBBBBHHHBB"
#             uptime, reset_cause, bno_state, bno_resets, tof_ok_mask, pca_ok, link_up, estop,
#             loop_us_max, rx_bad_crc, brownouts, fw_major, fw_minor

RESET_CAUSES = {0: "unknown", 1: "power_on", 2: "watchdog", 3: "lockup", 4: "software", 5: "pin",
                6: "brownout", 7: "jtag", 8: "temp", 9: "csu"}
BNO_STATES = {0: "absent", 1: "ok", 2: "stalled", 3: "resetting", 4: "recovered"}


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


# ---------------------------------------------------------------- v2 codec
def v2_beans_payload(intake_upper: bool, intake_lower: bool, separator: str) -> int:
    return (0x01 if intake_upper else 0) | (0x02 if intake_lower else 0) | ((SEP_CODE[separator] & 0x03) << 2)


def v2_benefits_payload(benefit1: bool, benefit2: bool, box_visible: bool = False) -> int:
    return (0x01 if benefit1 else 0) | (0x02 if benefit2 else 0) | (0x04 if box_visible else 0)


def v2_frame(seq: int, phase: int, payload: int, status: int) -> bytes:
    body = bytes([V2, seq & 0xFF, phase, payload & 0xFF, status & 0xFF])
    return bytes([SOF1, SOF2]) + body + bytes([crc8(body)])


def v2_decode(phase: int, payload: int, status: int) -> dict:
    d = {"phase": phase, "intake_upper": False, "intake_lower": False, "separator": "neutral",
         "benefit1": False, "benefit2": False, "box_visible": False, "separator_invalid": False, "status": status}
    if phase == PHASE_BEANS:
        d["intake_upper"] = bool(payload & 0x01)
        d["intake_lower"] = bool(payload & 0x02)
        sep = (payload & 0x0C) >> 2
        d["separator_invalid"] = sep == SEP_INVALID
        d["separator"] = "neutral" if sep == SEP_INVALID else SEP_NAME[sep]
    elif phase == PHASE_BENEFITS:
        d["benefit1"], d["benefit2"], d["box_visible"] = bool(payload & 1), bool(payload & 2), bool(payload & 4)
    return d


def _v2_reserved_ok(phase, payload, status):
    if status & ST_RESERVED:
        return False
    if phase in (PHASE_IDLE, PHASE_HALT):
        return payload == 0
    if phase == PHASE_BEANS:
        return payload & 0xF0 == 0
    if phase == PHASE_BENEFITS:
        return payload & 0xF8 == 0
    return False


# ---------------------------------------------------------------- v3 codec
def v3_frame(seq: int, mtype: int, payload: bytes = b"") -> bytes:
    if len(payload) > V3_MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = bytes([V3, seq & 0xFF, mtype, len(payload)]) + payload
    return bytes([SOF1, SOF2]) + body + bytes([crc8(body)])


def drive(vx: float, vy: float, wz: float, heading_hold=False, open_loop=False) -> bytes:
    def c16(v):
        return max(-32768, min(32767, int(round(v))))
    flags = (DRIVE_FLAG_HEADING_HOLD if heading_hold else 0) | (DRIVE_FLAG_OPEN_LOOP if open_loop else 0)
    return struct.pack("<hhhB", c16(vx * 1000), c16(vy * 1000), c16(wz * 1000), flags)


def act(elevator=None, intake_upper=False, intake_lower=False, separator="neutral", benefit1=False,
        benefit2=False) -> bytes:
    return struct.pack("<BBBB", ELEV_CODE[elevator], (1 if intake_upper else 0) | (2 if intake_lower else 0),
                       SEP_CODE[separator], (1 if benefit1 else 0) | (2 if benefit2 else 0))


def heartbeat(status: int, ms: int) -> bytes:
    return struct.pack("<BI", status & 0x7F, ms & 0xFFFFFFFF)


def test_cmd(test_id: int, fmt: str = "", *args) -> bytes:
    return struct.pack("<B" + fmt, test_id, *args)


# name -> (TEST id, struct format, per-arg scale, number of required args)
TEST_SPECS = {
    "motor_pwm": (T_MOTOR_PWM, "BhH", (1, 1, 1)),         # motor 0..3, pwm -255..255, ms
    "motor_rpm": (T_MOTOR_RPM, "BhH", (1, 10, 1)),        # motor, rpm, ms
    "servo_us": (T_SERVO_US, "BH", (1, 1)),               # PCA channel, pulse us
    "servo_deg": (T_SERVO_DEG, "BH", (1, 10)),            # PCA channel, deg
    "servo_pose": (T_SERVO_POSE, "BB", (1, 1)),           # SERVO_IDS id, pose id
    "servo_limits": (T_SERVO_LIMITS, "BHHhh", (1, 1, 1, 10, 10)),
    "elevator": (T_ELEVATOR, "hH", (1, 1)),               # pwm (+ up), ms
    "tof_rescan": (T_TOF_RESCAN, "", ()),
    "bno_reset": (T_BNO_RESET, "", ()),
    "enc_zero": (T_ENC_ZERO, "", ()),
    "wheel_gains": (T_WHEEL_GAINS, "Bffff", (1, 1, 1, 1, 1)),   # wheel (255 = all), kp, ki, kd, kff
    "save_config": (T_SAVE_CONFIG, "", ()),
    "servo_pose_set": (T_SERVO_POSE_SET, "BBH", (1, 1, 10)),   # SERVO_IDS id, pose id, deg
    "yaw_gains": (T_YAW_GAINS, "ffff", (1, 1, 1, 1)),          # kp, ki, kd, omega_max (normalised, 0..1)
}


# Accepted ranges per argument (inclusive, in user units, before scaling). The firmware checks the same
# ranges and answers ACK_BAD_ARGS; validating here gives the WebUI a 400 instead of a silent NACK.
TEST_RANGES = {
    "motor_pwm": ((0, 3), (-255, 255), (0, 10000)),
    "motor_rpm": ((0, 3), (-200, 200), (0, 10000)),
    "servo_us": ((0, 15), (400, 2600)),
    "servo_deg": ((0, 15), (0, 180)),
    "servo_pose": ((0, 4), (0, 2)),
    "servo_limits": ((0, 15), (400, 2600), (400, 2600), (0, 180), (0, 180)),
    "elevator": ((-255, 255), (0, 15000)),
    "wheel_gains": ((0, 255), (0, 100), (0, 100), (0, 100), (0, 100)),
    "servo_pose_set": ((0, 4), (0, 2), (0, 180)),
    "yaw_gains": ((0, 100), (0, 100), (0, 100), (0, 1)),
}


def build_command(name: str, args=()) -> tuple[int, bytes]:
    """WebUI / ROS service test name + numeric args -> (v3 message type, payload)."""
    args = list(args)
    if name == "drive":
        vx, vy, wz = (list(args) + [0.0, 0.0, 0.0])[:3]
        flags = int(args[3]) if len(args) > 3 else 0
        return CMD_DRIVE, drive(vx, vy, wz, bool(flags & DRIVE_FLAG_HEADING_HOLD), bool(flags & DRIVE_FLAG_OPEN_LOOP))
    if name == "wheels":
        if len(args) != 4:
            raise ValueError("wheels needs 4 rpm values (UL UR LL LR)")
        return CMD_WHEELS, struct.pack("<4h", *[int(round(a * 10)) for a in args])
    if name == "estop":
        return ESTOP, bytes([1 if (not args or args[0]) else 0])
    if name not in TEST_SPECS:
        raise ValueError(f"unknown test {name!r}; known: {sorted(TEST_SPECS) + ['drive', 'wheels', 'estop']}")
    tid, fmt, scale = TEST_SPECS[name]
    if len(args) != len(scale):
        raise ValueError(f"{name} needs {len(scale)} args, got {len(args)}")
    for i, (a, rng) in enumerate(zip(args, TEST_RANGES.get(name, ()))):
        if not rng[0] <= float(a) <= rng[1]:
            raise ValueError(f"{name} arg {i} = {a} out of range [{rng[0]}, {rng[1]}]")
    if name == "wheel_gains" and not (int(args[0]) <= 3 or int(args[0]) == 255):
        raise ValueError("wheel_gains wheel must be 0..3 or 255 (all)")
    if name in ("servo_pose", "servo_pose_set") and int(args[1]) > (2 if int(args[0]) == SERVO_IDS["separator"] else 1):
        raise ValueError(f"{name}: only the separator has a pose 2")
    if name == "servo_limits" and not (args[1] < args[2] and args[3] < args[4]):
        raise ValueError("servo_limits needs min_us < max_us and min_deg < max_deg")
    vals = []
    for a, s, f in zip(args, scale, fmt):
        vals.append(float(a) if f == "f" else int(round(float(a) * s)))
    return TEST, test_cmd(tid, fmt, *vals)


@dataclass
class Frame:
    version: int
    seq: int
    mtype: int                    # v3 TYPE, or v2 PHASE
    payload: bytes
    status: int = 0               # v2 only


class FrameParser:
    """Byte-at-a-time parser for v2 and v3 frames, resyncing like VisionProtocol.cpp."""

    def __init__(self):
        self.buf = bytearray()
        self.errors = {"crc": 0, "version": 0, "reserved": 0, "length": 0}

    def _resync(self, drop):
        i = drop
        while i < len(self.buf) and self.buf[i] != SOF1:
            i += 1
        del self.buf[:i]

    def feed(self, data: bytes) -> list[Frame]:
        out = []
        for b in data:
            self.buf.append(b)
            while True:
                f = self._try()
                if f is None:
                    break
                if f is not False:
                    out.append(f)
        return out

    def _try(self):
        """None = need more bytes; False = consumed garbage, try again; Frame = got one."""
        buf = self.buf
        if not buf:
            return None
        if buf[0] != SOF1:
            self._resync(0)
            return False if buf else None
        if len(buf) < 3:
            return None
        if buf[1] != SOF2:
            self._resync(1)
            return False
        ver = buf[2]
        if ver == V2:
            if len(buf) < V2_LEN:
                return None
            body = bytes(buf[2:7])
            if crc8(body) != buf[7]:
                self.errors["crc"] += 1
                self._resync(1)
                return False
            _, seq, phase, payload, status = body
            if phase > PHASE_HALT or not _v2_reserved_ok(phase, payload, status):
                self.errors["reserved"] += 1
                self._resync(1)
                return False
            del buf[:V2_LEN]
            return Frame(V2, seq, phase, bytes([payload]), status)
        if ver == V3:
            if len(buf) < 6:
                return None
            n = buf[5]
            if n > V3_MAX_PAYLOAD:
                self.errors["length"] += 1
                self._resync(1)
                return False
            if len(buf) < 7 + n:
                return None
            body = bytes(buf[2:6 + n])
            if crc8(body) != buf[6 + n]:
                self.errors["crc"] += 1
                self._resync(1)
                return False
            seq, mtype = buf[3], buf[4]
            payload = bytes(buf[6:6 + n])
            del buf[:7 + n]
            return Frame(V3, seq, mtype, payload)
        self.errors["version"] += 1
        self._resync(1)
        return False


# ---------------------------------------------------------------- telemetry decode
@dataclass
class TelemFast:
    ms: int
    ticks: tuple
    rpm: tuple
    bno_yaw_deg: float
    flags: int


@dataclass
class TelemSensors:
    tof_m: dict                   # name -> metres or None
    tof_status: tuple
    ir: dict
    limit_top: bool
    limit_bottom: bool
    elevator: str
    battery_v: float


@dataclass
class Health:
    uptime_ms: int
    reset_cause: str
    bno_state: str
    bno_resets: int
    tof_ok_mask: int
    pca_ok: bool
    link_up: bool
    estop: bool
    loop_us_max: int
    rx_bad_crc: int
    brownouts: int
    fw: str
    extra: dict = field(default_factory=dict)


TOF_ORDER = ("front_right", "front_left", "rear_left", "rear_right")   # TCA ch 0, 2, 3, 4 (pins.h)
IR_ORDER = ("front_left", "front_right", "rear_left", "rear_right")


def decode(f: Frame):
    if f.version != V3:
        return None
    p = f.payload
    if f.mtype == TELEM_FAST and len(p) == struct.calcsize(TELEM_FAST_FMT):
        v = struct.unpack(TELEM_FAST_FMT, p)
        return TelemFast(v[0], tuple(v[1:5]), tuple(x / 10 for x in v[5:9]), v[9] / 100.0, v[10])
    if f.mtype == TELEM_SENSORS and len(p) == struct.calcsize(TELEM_SENSORS_FMT):
        v = struct.unpack(TELEM_SENSORS_FMT, p)
        tof = {n: (None if mm in (0, 0xFFFF) else mm / 1000.0) for n, mm in zip(TOF_ORDER, v[0:4])}
        ir = {n: bool(v[8] >> i & 1) for i, n in enumerate(IR_ORDER)}
        return TelemSensors(tof, tuple(v[4:8]), ir, bool(v[9] & 1), bool(v[9] & 2), ELEV_STATE.get(v[10], "unknown"),
                            v[11] / 1000.0)
    if f.mtype == HEALTH and len(p) == struct.calcsize(HEALTH_FMT):
        v = struct.unpack(HEALTH_FMT, p)
        return Health(v[0], RESET_CAUSES.get(v[1], "unknown"), BNO_STATES.get(v[2], "unknown"), v[3], v[4],
                      bool(v[5]), bool(v[6]), bool(v[7]), v[8], v[9], v[10], f"{v[11]}.{v[12]}")
    if f.mtype == ACK and len(p) == 3:
        return {"ack_type": p[0], "ack_seq": p[1], "result": p[2]}
    if f.mtype == LOG:
        return {"log": p.decode("utf-8", "replace")}
    return None


def encode_telem_fast(t: TelemFast) -> bytes:
    return struct.pack(TELEM_FAST_FMT, t.ms & 0xFFFFFFFF, *[int(x) for x in t.ticks],
                       *[int(round(r * 10)) for r in t.rpm], int(round(t.bno_yaw_deg * 100)), t.flags)


def encode_telem_sensors(s: TelemSensors) -> bytes:
    mm = [0xFFFF if s.tof_m.get(n) is None else int(round(s.tof_m[n] * 1000)) for n in TOF_ORDER]
    ir = sum((1 << i) for i, n in enumerate(IR_ORDER) if s.ir.get(n))
    el = {v: k for k, v in ELEV_STATE.items()}.get(s.elevator, 0)
    return struct.pack(TELEM_SENSORS_FMT, *mm, *s.tof_status, ir, (1 if s.limit_top else 0) | (2 if s.limit_bottom else 0),
                       el, int(round(s.battery_v * 1000)))


def encode_health(h: Health) -> bytes:
    rc = {v: k for k, v in RESET_CAUSES.items()}.get(h.reset_cause, 0)
    bs = {v: k for k, v in BNO_STATES.items()}.get(h.bno_state, 0)
    ma, mi = (int(x) for x in h.fw.split("."))
    return struct.pack(HEALTH_FMT, h.uptime_ms, rc, bs, h.bno_resets, h.tof_ok_mask, int(h.pca_ok), int(h.link_up),
                       int(h.estop), h.loop_us_max, h.rx_bad_crc, h.brownouts, ma, mi)


class Sequencer:
    def __init__(self):
        self.seq = 0

    def next(self) -> int:
        self.seq = (self.seq + 1) & 0xFF
        return self.seq


def golden_frames() -> dict:
    """Reference frames shared with the firmware unit test (docs/PROTOCOL.md)."""
    return {
        "v2_beans_upper_left": v2_frame(1, PHASE_BEANS, v2_beans_payload(True, False, "left"), ST_ORIN_READY),
        "v2_benefits_b2": v2_frame(2, PHASE_BENEFITS, v2_benefits_payload(False, True), ST_ORIN_READY),
        "v3_drive": v3_frame(7, CMD_DRIVE, drive(0.25, -0.1, 0.5)),
        "v3_act": v3_frame(8, CMD_ACT, act("up", True, False, "right", True, False)),
        "v3_heartbeat": v3_frame(9, HEARTBEAT, heartbeat(ST_ORIN_READY, 123456)),
        "v3_estop": v3_frame(10, ESTOP, bytes([1])),
    }


def parse_one(data: bytes) -> Optional[Frame]:
    fs = FrameParser().feed(data)
    return fs[0] if fs else None
