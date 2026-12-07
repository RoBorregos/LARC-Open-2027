"""Omni kinematics: inverse matches the original ComputeXYW, forward is its exact inverse."""
import math

import numpy as np
import pytest

from larc_core import kinematics as K


def compute_xyw_original(vx, vy, omega):
    """OmniMotors::ComputeXYW(vx, vy, -omega) from the RoBorregos firmware (unit speeds)."""
    out = []
    for a in (135, 45, -135, -45):
        r = math.radians(a)
        out.append(math.cos(r) * vx + math.sin(r) * vy - omega)
    return np.array(out)


@pytest.mark.parametrize("v", [(0.2, 0, 0), (0, 0.2, 0), (0, 0, 0.8), (0.1, -0.15, 0.3), (-0.2, 0.05, -0.5)])
def test_inverse_matches_original_signs(v):
    vx, vy, wz = v
    cfg = K.OmniConfig()
    rpm = K.inverse(vx, vy, wz, cfg)
    ref = compute_xyw_original(vx, vy, wz * cfg.rot_radius)
    ref = ref / (math.pi * cfg.wheel_diameter) * 60
    m = np.max(np.abs(ref))
    if m > cfg.max_rpm:
        ref *= cfg.max_rpm / m
    assert np.allclose(rpm, ref)


@pytest.mark.parametrize("v", [(0.1, 0.0, 0.0), (0.0, -0.1, 0.0), (0.0, 0.0, 0.5), (0.07, 0.05, -0.3)])
def test_forward_inverts_inverse(v):
    cfg = K.OmniConfig()
    rpm = K.inverse(*v, cfg)
    dt = 0.1
    dist = rpm / 60 * math.pi * cfg.wheel_diameter * dt
    assert np.allclose(K.forward(dist, cfg), np.array(v) * dt, atol=1e-9)


def test_saturation_keeps_direction():
    rpm = K.inverse(2.0, 1.0, 0.0)
    assert np.max(np.abs(rpm)) == pytest.approx(120.0)
    small = K.inverse(0.02, 0.01, 0.0)
    assert np.allclose(rpm / np.linalg.norm(rpm), small / np.linalg.norm(small))


def test_wheel_odometry_wraps():
    cfg = K.OmniConfig()
    odo = K.WheelOdometry(cfg)
    start = np.array([2 ** 31 - 10] * 4)
    odo.update(start)
    rpm = K.inverse(0.1, 0, 0, cfg)
    ticks = np.round(rpm / 60 * 1.0 * np.array(cfg.ppr)).astype(np.int64)    # one second
    wrapped = (start + ticks + 2 ** 31) % 2 ** 32 - 2 ** 31
    dx, dy, dth = odo.update(wrapped)
    assert dx == pytest.approx(0.1, rel=0.02) and abs(dy) < 2e-3 and abs(dth) < 1e-2
