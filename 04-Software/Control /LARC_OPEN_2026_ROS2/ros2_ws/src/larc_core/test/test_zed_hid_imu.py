"""ZED IMU over HID: report parsing, axis mapping and the orientation filter."""
import math

import numpy as np
import pytest

from larc_core import zed_hid_imu as Z
from larc_core.localization import R_to_euler_zyx, chassis_tilt_from_imu, quat_to_R


def raw_report(ts=0, gyro=(0, 0, 0), acc=(0, 0, 0), invalid=0, temp=3500):
    vals = [Z.REP_SENSOR_DATA, invalid, ts, *gyro, *acc, 0, 0, 0, temp, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0]
    return Z.RAW.pack(*vals) + b"\0\0"          # HID reads are padded to 64 bytes


def test_parse_scales_and_rejects():
    s = Z.parse_report(raw_report(ts=25600, gyro=(3277, 0, -3277), acc=(4096, 0, 0)))
    assert s.t == pytest.approx(1.0)            # 25600 ticks * 39.0625 us
    assert s.gyro_dps[0] == pytest.approx(100.0, rel=1e-3) and s.gyro_dps[2] == pytest.approx(-100.0, rel=1e-3)
    assert s.acc[0] == pytest.approx(Z.GRAVITY)  # 4096 LSB = 1 g on +-4 g
    assert s.temp_c == pytest.approx(35.0)
    assert Z.parse_report(raw_report(invalid=1)) is None
    assert Z.parse_report(b"\x02" + bytes(63)) is None
    assert Z.parse_report(b"\x01\x00") is None


def test_axes_matrix():
    R = Z.axes_matrix(Z.DEFAULT_AXES)
    assert np.allclose(R @ [-1, 0, 0], [0, 0, 1])  # raw -x (up on the robot) -> imu_link z
    assert np.allclose(R @ [0, 0, -1], [1, 0, 0])  # raw -z (out of the lenses) -> imu_link x
    with pytest.raises(ValueError):
        Z.axes_matrix(["+x", "+y", "-z"])          # mirror
    with pytest.raises(ValueError):
        Z.axes_matrix(["+x", "+x", "+z"])


def feed(filt, t0, seconds, gyro_raw_dps, acc_raw, rate=400.0, noise=None, rng=None):
    out = None
    n = int(seconds * rate)
    for i in range(n):
        g = np.asarray(gyro_raw_dps, float)
        if noise:
            g = g + rng.normal(0, noise, 3)
        out = filt.update(Z.Sample(t0 + i / rate, tuple(g), tuple(acc_raw), 35.0)) or out
    return out, t0 + n / rate


LEVEL_ACC = (-Z.GRAVITY, 0.0, 0.0)                   # raw -x up (camera upright)


def test_bias_calibration_and_level_orientation():
    rng = np.random.default_rng(1)
    f = Z.ImuFilter(gyro_scale=1.0)
    bias_raw = (0.145, -0.172, 0.130)
    out, t = feed(f, 0.0, 1.0, bias_raw, LEVEL_ACC, noise=0.08, rng=rng)
    assert out is None and not f.calibrated            # still calibrating
    out, t = feed(f, t, 2.0, bias_raw, LEVEL_ACC, noise=0.08, rng=rng)
    q, w, a = out
    assert np.degrees(np.abs(w)).max() < 0.1           # bias removed
    assert np.allclose(a, [0, 0, Z.GRAVITY], atol=1e-6)
    yaw, pitch, roll = R_to_euler_zyx(quat_to_R(q))
    assert abs(math.degrees(pitch)) < 0.05 and abs(math.degrees(roll)) < 0.05


def test_calibration_waits_for_stillness():
    f = Z.ImuFilter(calib_s=2.0)
    out, t = feed(f, 0.0, 3.0, (0, 0, 60.0), LEVEL_ACC)      # turning: never calibrates
    assert not f.calibrated
    feed(f, t, 2.1, (0, 0, 0), LEVEL_ACC)
    assert f.calibrated


def test_yaw_turn_uses_gyro_scale():
    f = Z.ImuFilter(gyro_scale=1.025)
    _, t = feed(f, 0.0, 2.5, (0, 0, 0), LEVEL_ACC)
    # turn about raw -x (= up) at 90/1.025 deg/s raw for 4 s -> 360 deg true
    q0 = f.Rwb.copy()
    out, t = feed(f, t, 4.0, (-90.0 / 1.025, 0, 0), LEVEL_ACC)
    q, w, _ = out
    assert math.degrees(w[2]) == pytest.approx(90.0, rel=1e-6)      # yaw rate about imu z
    dyaw = R_to_euler_zyx(f.Rwb @ q0.T)[0]
    assert abs(math.degrees(dyaw)) < 0.5                            # full turn back to start


def test_tilt_converges_to_gravity():
    """Camera pitched nose-down 10 deg after calibrating level: the filter follows within a few tau."""
    f = Z.ImuFilter(tilt_tau_s=0.5)
    _, t = feed(f, 0.0, 2.5, (0, 0, 0), LEVEL_ACC)
    p = math.radians(10)
    R_imu_raw = Z.axes_matrix(Z.DEFAULT_AXES)
    # world up seen in imu_link when nose-down by p about imu y: rotate [0,0,g]
    up_imu = np.array([-math.sin(p), 0, math.cos(p)]) * Z.GRAVITY
    acc_raw = R_imu_raw.T @ up_imu
    out, _ = feed(f, t, 5.0, (0, 0, 0), tuple(acc_raw))
    pitch, roll = chassis_tilt_from_imu(out[0], 0.0, 0.0)
    assert math.degrees(pitch) == pytest.approx(10.0, abs=0.2)      # pitch > 0 = nose down
    assert abs(math.degrees(roll)) < 0.2
