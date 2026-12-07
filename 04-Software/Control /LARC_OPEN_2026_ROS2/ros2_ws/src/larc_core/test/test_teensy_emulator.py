"""Firmware behaviour model: link watchdog safe stop, e-stop, odometry from ticks, tests + ACKs."""
import numpy as np
import pytest

from larc_core import kinematics as K
from larc_core import protocol as P
from larc_core.teensy_emulator import TeensyEmulator


class Host:
    def __init__(self):
        self.emu = TeensyEmulator()
        self.seq = P.Sequencer()
        self.parser = P.FrameParser()
        self.odo = K.WheelOdometry()
        self.pose = np.zeros(3)
        self.last = {}
        self.acks = []

    def send(self, mtype, payload=b""):
        self.emu.write(P.v3_frame(self.seq.next(), mtype, payload))

    def run(self, seconds, drive=None, heartbeat=True, dt=0.005):
        for _ in range(int(round(seconds / dt))):
            if drive is not None:
                self.send(P.CMD_DRIVE, P.drive(*drive))
            elif heartbeat:
                self.send(P.HEARTBEAT, P.heartbeat(P.ST_ORIN_READY, 0))
            self.emu.tick(dt)
            for f in self.parser.feed(self.emu.read()):
                d = P.decode(f)
                if isinstance(d, P.TelemFast):
                    dx, dy, dth = self.odo.update(d.ticks)
                    c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
                    self.pose += [c * dx - s * dy, s * dx + c * dy, dth]
                if f.mtype == P.ACK:
                    self.acks.append(d)
                self.last[f.mtype] = d


def test_drive_forward_odometry():
    h = Host()
    h.run(2.0, drive=(0.2, 0.0, 0.0))
    assert h.pose[0] == pytest.approx(0.2 * 2.0, abs=0.03)
    assert abs(h.pose[1]) < 0.005 and abs(h.pose[2]) < 0.01


def test_drive_strafe_and_rotate():
    h = Host()
    h.run(1.0, drive=(0.0, 0.15, 0.0))
    assert h.pose[1] == pytest.approx(0.15, abs=0.02) and abs(h.pose[0]) < 0.005
    h2 = Host()
    h2.run(1.0, drive=(0.0, 0.0, 0.6))
    assert h2.pose[2] == pytest.approx(0.6, abs=0.06)


def test_link_watchdog_safe_stop():
    h = Host()
    h.run(0.5, drive=(0.2, 0.0, 0.0))
    assert np.max(np.abs(h.emu.rpm)) > 10
    h.run(1.0, drive=None, heartbeat=False)          # host goes silent
    assert not h.emu.link_up
    assert np.max(np.abs(h.emu.rpm)) < 1.0
    assert h.last[P.HEALTH].link_up is False


def test_estop_blocks_drive_and_tests():
    h = Host()
    h.send(P.ESTOP, bytes([1]))
    h.run(0.5, drive=(0.2, 0, 0))
    assert np.max(np.abs(h.emu.rpm)) < 1e-6
    mt, pl = P.build_command("motor_pwm", [0, 200, 500])
    h.send(mt, pl)
    h.run(0.05)
    assert h.acks[-1]["result"] == P.ACK_ESTOP


def test_motor_pwm_test_spins_one_wheel():
    h = Host()
    mt, pl = P.build_command("motor_pwm", [2, 128, 400])
    h.send(mt, pl)
    h.run(0.3)
    assert h.acks[-1]["result"] == P.ACK_OK
    assert abs(h.emu.rpm[2]) > 30 and np.all(np.abs(h.emu.rpm[[0, 1, 3]]) < 1e-6)
    h.run(0.5)
    assert abs(h.emu.rpm[2]) < 5


def test_elevator_and_limits():
    h = Host()
    h.send(P.CMD_ACT, P.act("up"))
    h.run(9.5)
    s = h.last[P.TELEM_SENSORS]
    assert s.elevator == "up" and s.limit_top and not s.limit_bottom


def test_bad_args_and_unknown():
    h = Host()
    with pytest.raises(ValueError):                  # the host refuses it ...
        P.build_command("servo_us", [6, 3000])
    h.send(P.TEST, P.test_cmd(P.T_SERVO_US, "BH", 6, 3000))   # ... and so does the firmware

    h.run(0.02)
    assert h.acks[-1]["result"] == P.ACK_BAD_ARGS
    with pytest.raises(ValueError):
        P.build_command("nope")
    with pytest.raises(ValueError):
        P.build_command("motor_pwm", [1])


def test_v2_frames_still_drive_the_servos():
    h = Host()
    h.emu.write(P.v2_frame(1, P.PHASE_BEANS, P.v2_beans_payload(True, False, "right"), P.ST_ORIN_READY))
    assert h.emu.servo_state["intake_upper"] == 1 and h.emu.servo_state["separator"] == 2
    h.emu.write(P.v2_frame(2, P.PHASE_BENEFITS, P.v2_benefits_payload(False, True), P.ST_ORIN_READY))
    assert h.emu.servo_state["benefit2"] == 1


@pytest.mark.parametrize("mtype,payload,result", [
    (P.CMD_DRIVE, b"\x00" * 6, P.ACK_BAD_ARGS),            # wrong length
    (P.CMD_DRIVE, b"\x00" * 6 + b"\x04", P.ACK_BAD_ARGS),  # unknown flag bit
    (P.CMD_WHEELS, b"\x00" * 7, P.ACK_BAD_ARGS),
    (P.CMD_ACT, bytes([0, 0, 3, 0]), P.ACK_BAD_ARGS),      # separator 3
    (P.CMD_ACT, bytes([3, 0, 0, 0]), P.ACK_BAD_ARGS),      # elevator 3
    (P.HEARTBEAT, b"\x00" * 4, P.ACK_BAD_ARGS),
    (P.ESTOP, b"", P.ACK_BAD_ARGS),
    (P.TEST, b"", P.ACK_BAD_ARGS),                         # empty TEST
    (0x55, b"\x01", P.ACK_UNKNOWN),
])
def test_malformed_commands_match_firmware(mtype, payload, result):
    """Same answers as firmware/include/CommandHandler.h (checked natively by test_handler_rejects_out_of_range)."""
    h = Host()
    h.send(mtype, payload)
    h.run(0.02)
    assert h.acks and h.acks[-1]["result"] == result


def test_servo_pose_set_and_yaw_gains():
    h = Host()
    for name, args in (("servo_pose_set", [2, 2, 140.5]), ("yaw_gains", [1.5, 0.01, 0.05, 0.3])):
        h.send(*P.build_command(name, args))
        h.run(0.02)
        assert h.acks[-1]["result"] == P.ACK_OK, name
    assert h.emu.poses[2][2] == pytest.approx(140.5)
    assert h.emu.yaw_gains == pytest.approx([1.5, 0.01, 0.05, 0.3])
    with pytest.raises(ValueError):
        P.build_command("servo_pose_set", [0, 2, 90])          # pose 2 exists only on the separator
    for payload in (P.test_cmd(P.T_SERVO_POSE_SET, "BBH", 0, 2, 900),     # firmware checks it too
                    P.test_cmd(P.T_SERVO_POSE_SET, "BBH", 5, 0, 900),
                    P.test_cmd(P.T_YAW_GAINS, "ffff", 1.0, 0.0, 0.0, 1.5)):
        h.send(P.TEST, payload)
        h.run(0.02)
        assert h.acks[-1]["result"] == P.ACK_BAD_ARGS
