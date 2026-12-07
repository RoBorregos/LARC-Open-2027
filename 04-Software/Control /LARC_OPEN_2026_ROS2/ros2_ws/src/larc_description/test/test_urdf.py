"""URDF / Xacro / MJCF sanity: tree, frames, ZED extrinsics, meshes present, MJCF compiles."""
from pathlib import Path
import math
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

PKG = Path(__file__).resolve().parents[1]


def _robot():
    return ET.parse(PKG / "urdf" / "larc_robot.urdf").getroot()


def test_urdf_tree():
    r = _robot()
    links = {e.get("name") for e in r.findall("link")}
    children = [j.find("child").get("link") for j in r.findall("joint")]
    assert len(children) == len(set(children)), "a link has two parents"
    assert links - set(children) == {"base_link"}
    for frame in ("zed2_camera_center", "zed2_left_camera_optical_frame", "zed2_imu_link", "tof_front_left",
                  "tof_front_right", "cam_separator", "cam_benefits", "elevator_carriage", "door_benefit1",
                  "door_benefit2", "separator_gate", "wheel_ul", "wheel_lr"):
        assert frame in links, frame


def test_zed_extrinsics():
    """Rear mount, level, looking backwards (placeholder x / z until the ZED position calibration)."""
    j = [j for j in _robot().findall("joint") if j.get("name") == "zed2_camera_center_joint"][0]
    xyz = [float(v) for v in j.find("origin").get("xyz").split()]
    rpy = [float(v) for v in j.find("origin").get("rpy").split()]
    assert xyz[0] < -0.1 and abs(xyz[1]) < 0.01 and 0.2 < xyz[2] < 0.6
    assert abs(math.degrees(rpy[1])) < 0.5 and abs(abs(math.degrees(rpy[2])) - 180.0) < 0.5


def test_meshes_exist():
    meshes = list(_robot().iter("mesh"))
    assert len(meshes) >= 10
    for m in meshes:
        name = m.get("filename").split("/")[-1]
        assert (PKG / "meshes" / name).exists(), name


@pytest.mark.skipif(shutil.which("xacro") is None, reason="xacro not installed")
def test_xacro_expands():
    out = subprocess.run(["xacro", str(PKG / "urdf" / "larc_robot.urdf.xacro"), "zed_pitch_deg:=38",
                          "zed_x:=-0.21", "zed_z:=0.41", "zed_yaw_deg:=175"],
                         capture_output=True, text=True, check=True).stdout
    root = ET.fromstring(out)
    j = [j for j in root.findall("joint") if j.get("name") == "zed2_camera_center_joint"][0]
    _, pitch, yaw = (float(v) for v in j.find("origin").get("rpy").split())
    x, _, z = (float(v) for v in j.find("origin").get("xyz").split())
    assert abs(math.degrees(pitch) - 38.0) < 0.1 and abs(math.degrees(yaw) - 175.0) < 0.1
    assert (x, z) == (-0.21, 0.41)


@pytest.mark.skipif(shutil.which("check_urdf") is None, reason="liburdfdom-tools not installed")
def test_check_urdf():
    subprocess.run(["check_urdf", str(PKG / "urdf" / "larc_robot.urdf")], check=True, capture_output=True)


def test_mjcf_compiles():
    mujoco = pytest.importorskip("mujoco")
    m = mujoco.MjModel.from_xml_path(str(PKG / "mjcf" / "larc_robot.xml"))
    assert m.njnt >= 9 and m.nmesh >= 10
