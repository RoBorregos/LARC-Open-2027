"""Protocol codec: v2 bit-exactness with VisionProtocol.cpp, v3 framing, resync, telemetry round trips."""
import struct

import pytest

from larc_core import protocol as P


def test_crc8_known_vectors():
    # CRC-8/SMBUS (poly 0x07, init 0): check value of "123456789" is 0xF4
    assert P.crc8(b"123456789") == 0xF4
    assert P.crc8(b"") == 0


def test_v2_frame_layout_matches_original():
    f = P.v2_frame(1, P.PHASE_BEANS, P.v2_beans_payload(True, False, "left"), P.ST_ORIN_READY)
    assert len(f) == 8
    assert f[:3] == bytes([0xAA, 0x55, 0x02])
    assert f[3] == 1 and f[4] == P.PHASE_BEANS
    # upper 0x01, lower 0x02, separator in bits 2..3
    assert f[5] == 0x01 | (P.SEP_LEFT << 2)
    assert f[6] == 0x40
    assert f[7] == P.crc8(f[2:7])


@pytest.mark.parametrize("upper,lower,sep,expect", [
    (False, False, "neutral", 0x00), (True, False, "neutral", 0x01), (False, True, "neutral", 0x02),
    (True, True, "right", 0x03 | 0x08), (False, False, "left", 0x04)])
def test_v2_beans_bits(upper, lower, sep, expect):
    assert P.v2_beans_payload(upper, lower, sep) == expect


def test_v2_benefits_bits():
    assert P.v2_benefits_payload(True, False) == 0x01
    assert P.v2_benefits_payload(False, True, True) == 0x06


def test_v2_decode_roundtrip_and_invalid_separator():
    d = P.v2_decode(P.PHASE_BEANS, 0x01 | (P.SEP_INVALID << 2), 0)
    assert d["separator"] == "neutral"             # invalid -> neutral, like VisionProtocol.cpp
    d = P.v2_decode(P.PHASE_BEANS, 0x02 | (P.SEP_RIGHT << 2), 0)
    assert d["intake_lower"] and not d["intake_upper"] and d["separator"] == "right"


def test_v2_reserved_bits_rejected():
    bad = bytearray(P.v2_frame(3, P.PHASE_BEANS, 0x10, 0))         # reserved 0xF0 set
    bad[7] = P.crc8(bytes(bad[2:7]))
    pr = P.FrameParser()
    assert pr.feed(bytes(bad)) == []
    assert pr.errors["reserved"] == 1


def test_v3_roundtrip_and_resync():
    frames = P.golden_frames()
    stream = b"\x00\x13\xAA\x00" + frames["v3_drive"] + b"\xAA\x55\x07garbage" + frames["v2_beans_upper_left"] \
        + frames["v3_act"]
    pr = P.FrameParser()
    out = pr.feed(stream)
    assert [f.version for f in out] == [3, 2, 3]
    assert out[0].mtype == P.CMD_DRIVE
    vx, vy, wz, flags = struct.unpack("<hhhB", out[0].payload)
    assert (vx, vy, wz, flags) == (250, -100, 500, 0)


def test_v3_bad_crc_counted_and_skipped():
    f = bytearray(P.golden_frames()["v3_heartbeat"])
    f[-1] ^= 0xFF
    pr = P.FrameParser()
    assert pr.feed(bytes(f) + P.golden_frames()["v3_estop"])[0].mtype == P.ESTOP
    assert pr.errors["crc"] == 1


def test_v3_byte_at_a_time():
    pr = P.FrameParser()
    got = []
    for b in P.golden_frames()["v3_act"]:
        got += pr.feed(bytes([b]))
    assert len(got) == 1 and got[0].mtype == P.CMD_ACT


def test_v3_oversize_rejected():
    body = bytes([P.V3, 1, P.LOG, 65]) + bytes(65)
    pr = P.FrameParser()
    assert pr.feed(b"\xAA\x55" + body + bytes([P.crc8(body)])) == []
    assert pr.errors["length"] == 1


def test_drive_saturates_int16():
    vx, vy, wz, _ = struct.unpack("<hhhB", P.drive(100.0, -100.0, 0.0))
    assert vx == 32767 and vy == -32768


def test_telemetry_roundtrips():
    t = P.TelemFast(123456, (1, -2, 3, 2 ** 31 - 1), (10.5, -20.0, 0.0, 119.9), -45.25, 3)
    f = P.parse_one(P.v3_frame(1, P.TELEM_FAST, P.encode_telem_fast(t)))
    assert P.decode(f) == t
    s = P.TelemSensors({"front_right": 0.25, "front_left": None, "rear_left": 1.0, "rear_right": 3.999},
                       (0, 4, 0, 0), {"front_left": True, "front_right": False, "rear_left": False,
                                      "rear_right": True}, True, False, "moving_up", 11.87)
    assert P.decode(P.parse_one(P.v3_frame(2, P.TELEM_SENSORS, P.encode_telem_sensors(s)))) == s
    h = P.Health(5000, "brownout", "recovered", 2, 0x0F, True, True, False, 812, 3, 1, "3.1")
    assert P.decode(P.parse_one(P.v3_frame(3, P.HEALTH, P.encode_health(h)))) == h


def test_golden_frames_hex_is_stable():
    """These exact bytes are also in firmware/test/test_native/golden.h (tools/gen_golden.py)."""
    g = {k: v.hex() for k, v in P.golden_frames().items()}
    assert g["v2_beans_upper_left"] == "aa5502010105" + "40" + "%02x" % P.crc8(bytes.fromhex("0201010540"))
    for k, v in P.golden_frames().items():
        assert P.parse_one(v) is not None, k


def test_servo_channels_preserve_pins_h():
    assert P.SERVO_CHANNELS == {"intake_upper": 6, "intake_lower": 4, "separator": 3, "benefit1": 1, "benefit2": 2}
    assert P.TOF_ORDER == ("front_right", "front_left", "rear_left", "rear_right")


def test_build_command_rejects_out_of_range():
    import pytest as _pt
    from larc_core import protocol as PP
    for name, args in [("motor_pwm", [4, 100, 100]), ("motor_pwm", [0, 300, 100]), ("servo_pose", [5, 0]),
                       ("servo_pose", [2, 3]), ("servo_us", [3, 3000]), ("wheel_gains", [7, 1, 1, 0, 1]),
                       ("servo_limits", [3, 2500, 500, 58, 149]), ("elevator", [400, 1000])]:
        with _pt.raises(ValueError):
            PP.build_command(name, args)
    assert PP.build_command("wheel_gains", [255, 0.5, 0.6, 0, 1.05])[0] == PP.TEST


def test_emulator_nacks_bad_motor_index():
    from larc_core import protocol as PP
    from larc_core.teensy_emulator import TeensyEmulator
    emu = TeensyEmulator()
    parser, seq = PP.FrameParser(), PP.Sequencer()
    raw = PP.v3_frame(seq.next(), PP.TEST, PP.test_cmd(PP.T_MOTOR_PWM, "BhH", 9, 100, 100))
    emu.write(raw)
    for _ in range(3):
        emu.tick(0.01)
    acks = [d for d in map(PP.decode, parser.feed(emu.read())) if isinstance(d, dict) and "ack_seq" in d]
    assert acks and acks[0]["result"] == PP.ACK_BAD_ARGS
