"""larc_bringup: config precedence, YAML sanity, launch files load, e2e helpers."""
import importlib.util
import math
import os
from pathlib import Path
import sys

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))

import larc_bringup  # noqa: E402


def _yaml(name):
    return yaml.safe_load((PKG / "config" / name).read_text())


def test_user_config_dir_env(tmp_path, monkeypatch):
    monkeypatch.setenv("LARC_CONFIG_DIR", str(tmp_path))
    assert larc_bringup.user_config_dir() == tmp_path


def test_user_copy_wins(tmp_path, monkeypatch):
    monkeypatch.setenv("LARC_CONFIG_DIR", str(tmp_path))
    (tmp_path / "robot.yaml").write_text("x: 1\n")
    assert larc_bringup.config_path("robot.yaml") == str(tmp_path / "robot.yaml")


def test_packaged_default_when_no_user_copy(tmp_path, monkeypatch):
    pytest.importorskip("ament_index_python")
    monkeypatch.setenv("LARC_CONFIG_DIR", str(tmp_path))
    try:
        p = larc_bringup.config_path("robot.yaml")
    except Exception as e:  # package not installed (plain pytest outside colcon)
        pytest.skip(f"larc_bringup not installed: {e}")
    assert p.endswith(os.path.join("config", "robot.yaml")) and os.path.isfile(p)


def test_robot_yaml_nodes():
    cfg = _yaml("robot.yaml")
    for node in ("localization", "vision", "mission", "teensy_bridge", "mujoco_sim"):
        assert "ros__parameters" in cfg[node], node
    tb = cfg["teensy_bridge"]["ros__parameters"]
    assert tb["ppr"] == [475.0, 482.0, 495.0, 475.0]          # Drive.cpp setPPR
    assert math.isclose(tb["wheel_diameter"], 0.109)
    m = cfg["mission"]["ros__parameters"]
    assert m["link_timeout_s"] == 0.5 and m["second_sweep"] is True


def test_calibration_matches_pins_h():
    cal = _yaml("calibration.yaml")["calibration"]
    ch = {k: v["channel"] for k, v in cal["servos"].items()}
    assert ch == {"intake_upper": 6, "intake_lower": 4, "separator": 3, "benefit1": 1, "benefit2": 2}
    for name, s in cal["servos"].items():
        assert 400 <= s["min_us"] < s["max_us"] <= 2600, name
        assert 0 <= s["min_deg"] < s["max_deg"] <= 180, name
    w = cal["wheels"]
    assert [w[k]["odom_ppr"] for k in ("UL", "UR", "LL", "LR")] == [475.0, 482.0, 495.0, 475.0]
    assert [w[k]["pid_ppr"] for k in ("UL", "UR", "LL", "LR")] == [190.0, 188.0, 188.0, 189.0]
    assert cal["wheel_loop"]["max_wheel_rpm"] == 120.0


def test_sorting_yaml_has_classes():
    s = _yaml("sorting.yaml")["sorting"]
    assert isinstance(s, dict) and s


@pytest.mark.parametrize("name", ["sim.launch.py", "robot.launch.py"])
def test_launch_description_builds(name, tmp_path, monkeypatch):
    pytest.importorskip("launch_ros")
    pytest.importorskip("ament_index_python")
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        get_package_share_directory("larc_description")
    except PackageNotFoundError:
        pytest.skip("workspace not installed")
    monkeypatch.setenv("LARC_CONFIG_DIR", str(tmp_path))
    spec = importlib.util.spec_from_file_location("ld", PKG / "launch" / name)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    assert len(ld.entities) > 5


def test_yaw_of_identity():
    pytest.importorskip("rclpy")
    from larc_bringup.e2e_check import yaw_of

    class Q:
        x = y = 0.0
        z = math.sin(0.3)
        w = math.cos(0.3)
    assert math.isclose(yaw_of(Q), 0.6, abs_tol=1e-9)


def test_zed_mount_consistent_and_xacro_args():
    """The ZED is at the rear, level, looking backwards; every node that models it agrees, and the URDF
    served by robot_state_publisher gets the same numbers (robot.yaml localization.cam_*)."""
    cfg = _yaml("robot.yaml")
    loc, vis = cfg["localization"]["ros__parameters"], cfg["vision"]["ros__parameters"]
    for k in ("cam_x", "cam_y", "cam_z", "cam_pitch_deg", "cam_yaw_deg"):
        assert loc[k] == vis[k], k
    m = cfg["mission"]["ros__parameters"]
    assert m["cam_yaw_deg"] == loc["cam_yaw_deg"] == 180.0 and m["cam_pitch_deg"] == loc["cam_pitch_deg"]
    assert m["scan_deg"] >= 90.0                         # a rear level camera needs the wide init scan
    args = larc_bringup.zed_xacro_args(str(PKG / "config" / "robot.yaml"))
    assert " zed_yaw_deg:=180.0" in args and f" zed_x:={float(loc['cam_x'])}" in args and len(args) == 5
    assert larc_bringup.zed_xacro_args(str(PKG / "config" / "missing.yaml")) == []


def test_zed_wrapper_overrides_floor_alignment():
    z = _yaml("zed_overrides.yaml")["/**"]["ros__parameters"]["pos_tracking"]
    assert z["floor_alignment"] is True and z["pos_tracking_enabled"] is True
