"""Sorting single-source-of-truth, ZED IMU transforms, separator bean colour classifier."""
import math
from pathlib import Path

import numpy as np
import pytest

from larc_core.bean_color import classify
from larc_core.localization import (chassis_tilt_from_imu, euler_zyx_to_R, imu_mount_R, quat_to_R, R_to_euler_zyx,
                                    R_to_quat, yaw_rate_from_imu)
from larc_core.sorting import SortingTable

CONFIG = Path(__file__).resolve().parents[3] / "src" / "larc_bringup" / "config" / "sorting.yaml"


# ---------------------------------------------------------------- sorting
def test_sorting_chain_default():
    s = SortingTable()
    assert s.side_for_color("red") == s.side_for_color("orange") == s.side_for_color("yellow") == "left"
    assert s.side_for_color("blue") == s.side_for_color("black") == "right"
    assert s.side_for_color("green") == "neutral"
    assert s.side_for_color("???") == "neutral"
    # each box is reached through exactly the door under its compartment
    assert s.door_for_box("red") == s.side_door[s.class_side["ripe"]]
    assert {s.door_for_box("red"), s.door_for_box("blue")} == {"benefit1", "benefit2"}


def test_sorting_rejects_inconsistent_tables():
    with pytest.raises(ValueError):
        SortingTable(class_box={"ripe": "red", "overripe": "red"})
    with pytest.raises(ValueError):
        SortingTable(side_door={"left": "benefit1", "right": "benefit1"})


def test_sorting_roundtrip_dict():
    s = SortingTable(side_door={"left": "benefit1", "right": "benefit2"})
    assert SortingTable.from_dict(s.to_dict()).chain() == s.chain()


@pytest.mark.skipif(not CONFIG.exists(), reason="bringup config not present")
def test_sorting_yaml_matches_code_default():
    assert SortingTable.load(CONFIG).chain() == SortingTable().chain()


# ---------------------------------------------------------------- IMU
@pytest.mark.parametrize("pitch,roll,mount,yaw", [(0, 0, 45, 0), (0.03, -0.02, 45, 0), (-0.05, 0.04, 38, 0),
                                                   (0.01, 0.0, 30, 0), (0.03, -0.02, 0, 180), (-0.04, 0.03, 10, 180)])
def test_chassis_tilt_from_zed_imu(pitch, roll, mount, yaw):
    R_wb = euler_zyx_to_R(0.7, pitch, roll)
    q = R_to_quat(R_wb @ imu_mount_R(mount, yaw))
    p2, r2 = chassis_tilt_from_imu(q, mount, yaw)
    assert p2 == pytest.approx(pitch, abs=1e-9) and r2 == pytest.approx(roll, abs=1e-9)


@pytest.mark.parametrize("mount,yaw", [(45, 0), (0, 180), (20, 180)])
def test_yaw_rate_from_imu(mount, yaw):
    w_body = np.array([0, 0, 0.4])
    w_imu = imu_mount_R(mount, yaw).T @ w_body
    assert yaw_rate_from_imu(w_imu, mount, yaw) == pytest.approx(0.4)


def test_rear_mount_imu_is_turned_round():
    """The rear ZED's imu_link x points backwards: a nose-down chassis pitch reads as nose-up."""
    q = R_to_quat(euler_zyx_to_R(0.0, 0.05, 0.0) @ imu_mount_R(0.0, 180.0))
    _, pitch_imu, _ = R_to_euler_zyx(quat_to_R(q))
    assert pitch_imu == pytest.approx(-0.05, abs=1e-9)
    assert chassis_tilt_from_imu(q, 0.0, 180.0)[0] == pytest.approx(0.05, abs=1e-9)


def test_sim_world_zed_imu_consistent():
    pytest.importorskip("mujoco")
    from larc_core.sim_world import SimConfig, SimWorld
    w = SimWorld(SimConfig(seed=5, robot="box"))
    try:
        w.command(0.0, 0.0, 0.5)
        for _ in range(30):
            w.step()
        q, gyro, acc = w.zed_imu()          # each read draws fresh sensor noise: compare to truth + bias
        pitch, roll = chassis_tilt_from_imu(q, w.cfg.cam_pitch_deg, w.cfg.cam_yaw_deg)
        tr = w.truth
        tol = 5 * w.cfg.em.imu_tilt_noise + 1e-6
        assert pitch == pytest.approx(tr.pitch + tr.tilt_bias[0], abs=tol)
        assert roll == pytest.approx(tr.roll + tr.tilt_bias[1], abs=tol)
        assert yaw_rate_from_imu(gyro, w.cfg.cam_pitch_deg, w.cfg.cam_yaw_deg) == pytest.approx(
            tr.w + tr.gbias, abs=5 * w.cfg.em.gyro_noise + 1e-6)
        assert abs(tr.w - 0.5) < 0.1
        assert np.linalg.norm(acc) == pytest.approx(9.81, abs=0.5)
    finally:
        w.close()


# ---------------------------------------------------------------- bean colour
def _bean_image(rgb, bg=(235, 235, 235)):
    import cv2
    img = np.full((240, 320, 3), bg, np.uint8)
    cv2.ellipse(img, (160, 120), (45, 32), 0, 0, 360, tuple(int(c) for c in rgb), -1)
    return img


@pytest.mark.parametrize("name,rgb", [("red", (200, 25, 25)), ("orange", (230, 120, 20)), ("yellow", (230, 210, 30)),
                                      ("green", (40, 170, 50)), ("blue", (30, 60, 200)), ("black", (20, 20, 22))])
def test_bean_color_classify(name, rgb):
    col, conf = classify(_bean_image(rgb))
    assert col == name and conf > 0.3


def test_bean_color_empty():
    assert classify(_bean_image((235, 235, 235)))[0] == "none"
