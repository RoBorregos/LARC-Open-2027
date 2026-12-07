"""Manual teleop with heading lock, against a toy yaw plant (rate-limited like the MuJoCo base)."""
import math

import numpy as np
import pytest

from larc_core.localizer import wrap
from larc_core.mission import Observation
from larc_core.teleop import HeadingLockTeleop, ManualDrive, TeleopConfig, axes_to_twist

DT = 0.02           # 50 Hz, the mission_node rate


class Plant:
    """Yaw follows the commanded rate with alpha_max 2 rad/s^2 (as the sim base), plus a drift that
    acts only while translating (wheel imbalance / slip), plus optional kicks."""

    def __init__(self, drift=0.0, alpha_max=2.0):
        self.yaw, self.rate, self.drift, self.alpha = 0.0, 0.0, drift, alpha_max

    def step(self, cmd):
        vx, vy, wz = cmd
        want = wz + (self.drift if math.hypot(vx, vy) > 1e-6 else 0.0)
        self.rate += max(-self.alpha * DT, min(self.alpha * DT, want - self.rate))
        self.yaw = wrap(self.yaw + self.rate * DT)


def run(tl, plant, t0, secs, vx=0.0, vy=0.0, wz=0.0, feed=True):
    t = t0
    for _ in range(int(round(secs / DT))):
        if feed:
            tl.set_input(t, vx, vy, wz)
        plant.step(tl.step(t, plant.yaw, plant.rate, "gyro"))
        t += DT
    return t


def test_axes_to_twist_normalises_diagonals():
    assert axes_to_twist(1, 0, 0, 0.3, 1.0) == pytest.approx((0.3, 0.0, 0.0))
    vx, vy, wz = axes_to_twist(1, -1, 0, 0.3, 1.0)       # W + D
    assert math.hypot(vx, vy) == pytest.approx(0.3) and vx > 0 > vy and wz == 0
    assert axes_to_twist(5, 0, -3, 0.3, 1.0) == pytest.approx((0.3, 0.0, -1.0))   # clamped


def test_lock_holds_heading_against_drift():
    tl, p = HeadingLockTeleop(), Plant(drift=0.15)       # ~9 deg/s of drift while driving
    run(tl, p, 0.0, 4.0, vx=0.3)
    assert tl.state == "locked" and tl.target == pytest.approx(0.0)
    assert abs(math.degrees(p.yaw)) < 0.5, f"steady error {math.degrees(p.yaw):.2f} deg"


def test_lock_recovers_from_kick_and_strafe():
    tl, p = HeadingLockTeleop(), Plant()
    t = run(tl, p, 0.0, 0.5, vy=0.3)                     # strafe left, latches 0
    p.yaw = math.radians(15)                             # bumped
    worst = 0.0
    for _ in range(25):
        t = run(tl, p, t, 0.2, vy=0.3)
        worst = min(worst, math.degrees(p.yaw))
    assert worst > -2.0, f"overshoot {worst:.2f} deg"   # integral does not wind up on the bump
    assert abs(math.degrees(p.yaw)) < 0.5


def test_spin_releases_then_relatches_without_snap_back():
    tl, p = HeadingLockTeleop(), Plant()
    t = run(tl, p, 0.0, 0.5, vx=0.3)
    t = run(tl, p, t, 1.0, vx=0.3, wz=1.0)               # W + Q: lock released
    assert tl.state == "spinning" and tl.target is None
    t = run(tl, p, t, 2.0, vx=0.3)                       # Q up: settle, latch where it stopped
    assert tl.state == "locked" and tl.target is not None
    assert math.degrees(tl.target) > 30                  # the new heading, not 0
    stopped_at = tl.target
    run(tl, p, t, 2.0, vx=0.3)
    assert abs(math.degrees(wrap(p.yaw - stopped_at))) < 0.5
    assert abs(math.degrees(wrap(tl.target - stopped_at))) < 1e-9


def test_release_all_stops_and_target_kept_between_taps():
    tl, p = HeadingLockTeleop(), Plant()
    t = run(tl, p, 0.0, 0.5, vx=0.3)
    target = tl.target
    t = run(tl, p, t, 0.4)                               # keys up
    assert tl.out == (0.0, 0.0, 0.0) and tl.state == "idle"
    assert tl.target == target                           # short pause keeps the latch
    t = run(tl, p, t, 1.0)
    assert tl.target is None                             # long pause: relatch on next press
    p.yaw = 0.5
    run(tl, p, t, 0.2, vx=0.3)
    assert tl.target == pytest.approx(0.5)


def test_deadman_zeroes_stale_input():
    tl, p = HeadingLockTeleop(TeleopConfig(deadman_s=0.3)), Plant()
    tl.set_input(0.0, 0.3, 0.0, 0.0)
    assert tl.step(0.1, 0.0, 0.0, "gyro")[0] == pytest.approx(0.3)
    run(tl, p, 0.12, 0.4, feed=False)
    assert tl.out == (0.0, 0.0, 0.0)


def test_source_change_relatches():
    tl = HeadingLockTeleop()
    tl.set_input(0.0, 0.3, 0.0, 0.0)
    tl.step(0.0, 0.2, 0.0, "gyro")
    assert tl.target == pytest.approx(0.2)
    tl.set_input(0.02, 0.3, 0.0, 0.0)
    tl.step(0.02, 1.4, 0.0, "localization")             # different zero: no 70 deg lurch
    assert tl.target == pytest.approx(1.4) and tl.out[2] == pytest.approx(0.0)


def test_no_yaw_translates_without_correction():
    tl = HeadingLockTeleop()
    tl.set_input(0.0, 0.2, 0.1, 0.0)
    assert tl.step(0.0, None, None, "") == (0.2, 0.1, 0.0)
    assert tl.state == "no_yaw"


def test_manual_drive_uses_localization_then_gyro():
    md = ManualDrive()
    md.set_input(0.0, 0.3, 0.0, 0.0)
    md.command(Observation(0.0, pose=np.array([1.0, 1.0, 0.7]), loc_state="tracking"), 0.0)
    assert md.status()["source"] == "localization" and md.teleop.target == pytest.approx(0.7)
    md.set_input(0.02, 0.3, 0.0, 0.0)
    md.command(Observation(0.02, yaw_rate=0.5, loc_state="init_scan"), 0.02)   # lost: gyro, from 0.7
    assert md.status()["source"] == "gyro"
    assert md.gyro_yaw == pytest.approx(0.7 + 0.5 * 0.02)
    md.reset()
    md.command(Observation(30.0, yaw_rate=0.5, loc_state="init_scan"), 30.0)   # no integration over the gap
    assert md.gyro_yaw == pytest.approx(0.71)
