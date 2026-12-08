"""Single source of the robot's 3D model: URDF, Xacro and MuJoCo MJCF are all generated
from the part list below, so the sim, RViz/TF and the docs can never disagree.

Geometry sources
- purchased parts: tessellated from the STEP files in robotAssy.zip (tools/step_to_meshes.py):
  goBILDA 3624 96 mm omni wheels, goBILDA 5202 motors, VL53L1X boards, BNO085, MG90S servos,
  L298N, XL4016, protoboard (Teensy 4.1), QTR-MD-08X, 300 mm linear actuator, rails, D-SUN IR;
- SolidWorks-native parts (plates, carriage, intake, sorter, doors) are not readable without
  SolidWorks: they are modelled parametrically from the dimensions the sim was validated with
  (robot 0.40 x 0.40 m, ZED at the rear looking backwards, intake mouth x 0.21, front ToFs x 0.20,
  y +-0.10, z 0.07) and the firmware (X-drive wheel angles 135/45/-135/-45 deg);
- off-the-shelf parts without STEP (ZED 2, Jetson Orin Nano dev kit, C920, PCA9685, LiPo)
  are boxes/cylinders with datasheet dimensions.

Frames: base_link at floor level under the robot centre, x forward (towards the trees when
picking), y left, z up. The ZED 2 sits at the rear, level, looking backwards (away from the trees);
its x / z are placeholders until the ZED position calibration (WebUI) measures them. Everything
visible to the ZED stays outside its frustum: no part sticks out behind the lens plane.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import os
from pathlib import Path
from typing import Optional

import numpy as np

# ------------------------------------------------------------------ key dimensions (metres)
WHEEL_R = 0.048            # goBILDA 3624-0014-0096 (CAD). Firmware odometry uses 0.109 m dia: calibrate.
WHEEL_W = 0.026
WHEEL_XY = 0.150           # X-drive: wheel centres at (+-0.15, +-0.15)
PLATE_Z = 0.076            # bottom deck top
DECK_Z = 0.206             # top deck top
# ZED 2 centre (between the lenses) in base_link. Rear mount, level, looking backwards. x / z are
# placeholders: the WebUI ZED position calibration measures them (robot.yaml cam_*).
ZED = dict(x=-0.19, y=0.0, z=0.35, pitch_deg=0.0, yaw_deg=180.0, baseline=0.12, size=(0.033, 0.175, 0.030))
ZED_ARGS = ("x", "y", "z", "pitch_deg", "yaw_deg")     # xacro args (robot.yaml cam_* -> robot_state_publisher)
ELEVATOR_STROKE = 0.15     # low row -> middle row (holder tops 0.39 / 0.54 / 0.69)
LOWER_MOUTH_Z = 0.411      # lower intake mouth centre at elevator "down" (low-row bean centre)
INTAKE_X = 0.21
TOFS = {  # name: (x, y, z, yaw)  -- same as the validated sim
    "tof_front_left": (0.20, 0.10, 0.07, 0.0),
    "tof_front_right": (0.20, -0.10, 0.07, 0.0),
    "tof_rear_left": (-0.20, 0.10, 0.07, math.pi),
    "tof_rear_right": (-0.20, -0.10, 0.07, math.pi),
}
# wheel name -> (x, y, motor index on the Teensy, kinematic angle deg)
WHEELS = {
    "wheel_ul": (WHEEL_XY, WHEEL_XY, 1, 135.0),
    "wheel_ur": (WHEEL_XY, -WHEEL_XY, 2, 45.0),
    "wheel_ll": (-WHEEL_XY, WHEEL_XY, 3, -135.0),
    "wheel_lr": (-WHEEL_XY, -WHEEL_XY, 4, -45.0),
}

C_ALU = (0.72, 0.74, 0.77, 1)
C_DARK = (0.16, 0.16, 0.18, 1)
C_PRINT = (0.10, 0.36, 0.72, 1)     # PETG prints
C_PCB = (0.05, 0.40, 0.18, 1)
C_GOLD = (0.85, 0.65, 0.15, 1)
C_RUBBER = (0.08, 0.08, 0.08, 1)


# ------------------------------------------------------------------ rotations
def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def R_to_quat_wxyz(R):
    tr = np.trace(R)
    if tr > 0:
        s = 0.5 / math.sqrt(tr + 1.0)
        return np.array([0.25 / s, (R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(max(1.0 + R[i, i] - R[j, j] - R[k, k], 1e-12))
    q = np.zeros(4)
    q[1 + i] = 0.25 * s
    q[1 + j] = (R[j, i] + R[i, j]) / s
    q[1 + k] = (R[k, i] + R[i, k]) / s
    q[0] = (R[k, j] - R[j, k]) / s
    return q


def R_to_rpy(R):
    """URDF rpy (fixed-axis X, Y, Z)."""
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


# ------------------------------------------------------------------ parts
@dataclass
class Part:
    name: str
    body: str                       # URDF link / MJCF body
    kind: str                       # box | cylinder | mesh
    size: tuple = ()                # box half-sizes / (radius, half-length) ; mesh: unused
    pos: tuple = (0, 0, 0)
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    rgba: tuple = C_ALU
    mesh: Optional[str] = None      # mesh name (meshes/<name>.stl, millimetres, recentred)
    fallback: Optional[tuple] = None   # box half-sizes used when the mesh file is missing
    mass: float = 0.0


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    kind: str                       # fixed | continuous | revolute | prismatic
    pos: tuple = (0, 0, 0)
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    axis: tuple = (0, 0, 1)
    limits: tuple = (0.0, 0.0)


def _cyl_along(axis_vec):
    """Rotation taking a z-axis cylinder onto axis_vec."""
    a = np.asarray(axis_vec, float)
    a /= np.linalg.norm(a)
    z = np.array([0, 0, 1.0])
    v = np.cross(z, a)
    s, c = np.linalg.norm(v), float(z @ a)
    if s < 1e-9:
        return np.eye(3) if c > 0 else rx(math.pi)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * ((1 - c) / s ** 2)


def build() -> tuple[list[Part], list[Joint]]:
    P: list[Part] = []
    J: list[Joint] = []
    add = P.append

    # ---------------- chassis (base_link)
    t = 0.006
    add(Part("deck_bottom_x", "base_link", "box", (0.200, 0.100, t / 2), (0, 0, PLATE_Z - t / 2), rgba=C_ALU, mass=0.45))
    add(Part("deck_bottom_y", "base_link", "box", (0.100, 0.200, t / 2), (0, 0, PLATE_Z - t / 2), rgba=C_ALU))
    add(Part("deck_top_rear", "base_link", "box", (0.105, 0.200, t / 2), (-0.095, 0, DECK_Z - t / 2), rgba=C_ALU, mass=0.35))
    add(Part("deck_top_front", "base_link", "box", (0.045, 0.200, t / 2), (0.155, 0, DECK_Z - t / 2), rgba=C_ALU))
    add(Part("deck_top_side_l", "base_link", "box", (0.050, 0.055, t / 2), (0.060, 0.145, DECK_Z - t / 2), rgba=C_ALU))
    add(Part("deck_top_side_r", "base_link", "box", (0.050, 0.055, t / 2), (0.060, -0.145, DECK_Z - t / 2), rgba=C_ALU))
    for i, (sx, sy) in enumerate([(0.185, 0.07), (0.185, -0.07), (-0.185, 0.07), (-0.185, -0.07),
                                  (0.07, 0.185), (-0.07, 0.185), (0.07, -0.185), (-0.07, -0.185)]):
        add(Part(f"standoff_{i}", "base_link", "cylinder", (0.004, (DECK_Z - PLATE_Z - t) / 2),
                 (sx, sy, (DECK_Z - t + PLATE_Z) / 2), rgba=C_GOLD))
    # bumper skirts (front skirt stays behind x = 0.20: invisible to the ZED)
    add(Part("skirt_front", "base_link", "box", (0.003, 0.10, 0.030), (0.197, 0, 0.040), rgba=C_PRINT))
    add(Part("skirt_rear", "base_link", "box", (0.003, 0.10, 0.012), (-0.197, 0, 0.040), rgba=C_PRINT))

    # ---------------- drive: X-drive, wheel axle along the corner diagonal
    for name, (wx, wy, idx, ang) in WHEELS.items():
        radial = np.array([wx, wy, 0.0]) / math.hypot(wx, wy)
        Rw = _cyl_along(radial)                       # wheel axle (mesh y / cylinder z) along radial
        # omni mesh: axle along its native y -> rotate y onto radial
        Rmesh = rz(math.atan2(radial[1], radial[0]) - math.pi / 2)
        J.append(Joint(f"{name}_joint", "base_link", name, "continuous", (wx, wy, WHEEL_R), np.eye(3),
                       axis=tuple(radial)))
        add(Part(f"{name}_visual", name, "mesh", (), (0, 0, 0), Rmesh, C_RUBBER, "omni_wheel_96mm",
                 fallback=(WHEEL_R, WHEEL_W / 2), mass=0.16))
        # motor + gearbox coaxial, inward (goBILDA 5202, 143 mm incl. shaft: centre 84 mm in)
        mc = np.array([wx, wy, WHEEL_R]) - radial * (WHEEL_W / 2 + 0.0715)
        add(Part(f"motor_m{idx}", "base_link", "mesh", (), tuple(mc), Rmesh, C_GOLD, "gobilda_5202_motor",
                 fallback=(0.019, 0.019, 0.071), mass=0.38))
        add(Part(f"motor_bracket_m{idx}", "base_link", "box", (0.022, 0.003, 0.012),
                 tuple(np.array([wx, wy, PLATE_Z - 0.018]) - radial * 0.035), Rmesh, C_ALU))

    # ---------------- electronics on the bottom deck
    add(Part("teensy_protoboard", "base_link", "mesh", (), (0.065, 0.0, PLATE_Z + 0.006), np.eye(3), C_PCB,
             "teensy_protoboard", fallback=(0.028, 0.042, 0.005), mass=0.05))
    add(Part("teensy41", "base_link", "box", (0.031, 0.009, 0.002), (0.065, 0.0, PLATE_Z + 0.013), rz(math.pi / 2),
             (0.1, 0.5, 0.2, 1)))
    add(Part("bno085", "base_link", "mesh", (), (0.0, 0.055, PLATE_Z + 0.012), rx(math.pi / 2), (0.15, 0.15, 0.4, 1),
             "bno085_board", fallback=(0.0127, 0.0115, 0.002)))
    add(Part("pca9685", "base_link", "box", (0.031, 0.0125, 0.004), (0.0, -0.06, PLATE_Z + 0.004), rgba=(0.1, 0.25, 0.6, 1)))
    add(Part("tca9548a", "base_link", "box", (0.0125, 0.0105, 0.002), (0.0, 0.0, PLATE_Z + 0.002), rgba=(0.1, 0.25, 0.6, 1)))
    add(Part("lipo_3s", "base_link", "box", (0.070, 0.0225, 0.0175), (0.0, 0.0, 0.040), rgba=(0.15, 0.15, 0.6, 1), mass=0.30))
    add(Part("l298n_a", "base_link", "mesh", (), (0.01, 0.135, DECK_Z + 0.013), rx(math.pi / 2), C_PCB, "l298n_driver",
             fallback=(0.022, 0.022, 0.013), mass=0.03))
    add(Part("l298n_b", "base_link", "mesh", (), (0.01, -0.135, DECK_Z + 0.013), rx(math.pi / 2), C_PCB, "l298n_driver",
             fallback=(0.022, 0.022, 0.013), mass=0.03))
    add(Part("xl4016", "base_link", "mesh", (), (-0.165, 0.135, DECK_Z + 0.013), rz(math.pi / 2), C_PCB, "xl4016_buck",
             fallback=(0.032, 0.0235, 0.013)))
    # QTR arrays + D-SUN IR (hardware kept; the ROS localization does not need them)
    add(Part("qtr_front", "base_link", "mesh", (), (0.17, 0.0, 0.012), rz(math.pi / 2), C_DARK, "qtrx_md_08x",
             fallback=(0.0305, 0.010, 0.0015)))
    add(Part("qtr_rear", "base_link", "mesh", (), (-0.17, 0.0, 0.012), rz(math.pi / 2), C_DARK, "qtrx_md_08x",
             fallback=(0.0305, 0.010, 0.0015)))
    add(Part("ir_front_left", "base_link", "mesh", (), (0.175, 0.150, 0.028), np.eye(3), C_PCB, "dsun_ir_detector",
             fallback=(0.016, 0.0115, 0.010)))
    add(Part("ir_front_right", "base_link", "mesh", (), (0.175, -0.150, 0.028), np.eye(3), C_PCB, "dsun_ir_detector",
             fallback=(0.016, 0.0115, 0.010)))

    # ---------------- ToFs (VL53L1X on 3D-printed brackets)
    for name, (x, y, z, yaw) in TOFS.items():
        J.append(Joint(f"{name}_joint", "base_link", name, "fixed", (x, y, z), rz(yaw)))
        # board faces +x of its link: board normal (mesh z) onto x
        add(Part(f"{name}_board", name, "mesh", (), (-0.002, 0, 0), ry(math.pi / 2), C_DARK, "vl53l1x_board",
                 fallback=(0.0016, 0.0127, 0.0089)))
        add(Part(f"{name}_bracket", name, "box", (0.006, 0.014, 0.012), (-0.010, 0, 0), rgba=C_PRINT))

    # ---------------- Jetson Orin Nano dev kit (top deck, rear) + fan
    add(Part("jetson_carrier", "base_link", "box", (0.050, 0.0395, 0.010), (-0.135, -0.075, DECK_Z + 0.010),
             rgba=(0.12, 0.12, 0.12, 1), mass=0.18))
    add(Part("jetson_heatsink", "base_link", "box", (0.035, 0.030, 0.009), (-0.135, -0.075, DECK_Z + 0.029),
             rgba=(0.55, 0.55, 0.58, 1)))
    add(Part("jetson_fan", "base_link", "cylinder", (0.020, 0.003), (-0.135, -0.075, DECK_Z + 0.041),
             rgba=(0.05, 0.05, 0.05, 1)))
    add(Part("usb_hub", "base_link", "box", (0.030, 0.015, 0.008), (-0.135, 0.07, DECK_Z + 0.008), rgba=C_DARK))

    # ---------------- ZED 2 on its mount at the rear: level, looking backwards (ZED dict)
    pitch, yaw = math.radians(ZED["pitch_deg"]), math.radians(ZED["yaw_deg"])
    J.append(Joint("zed2_camera_center_joint", "base_link", "zed2_camera_center", "fixed",
                   (ZED["x"], ZED["y"], ZED["z"]), rz(yaw) @ ry(pitch)))
    d, w, h = ZED["size"]
    add(Part("zed2_body", "zed2_camera_center", "box", (d / 2, w / 2 - h / 2, h / 2), (-d / 2 + 0.004, 0, 0),
             rgba=(0.12, 0.12, 0.13, 1), mass=0.17))
    for k, sy in (("l", 1), ("r", -1)):
        add(Part(f"zed2_end_{k}", "zed2_camera_center", "cylinder", (h / 2, d / 2),
                 (-d / 2 + 0.004, sy * (w / 2 - h / 2), 0), ry(math.pi / 2), (0.12, 0.12, 0.13, 1)))
        add(Part(f"zed2_lens_{k}", "zed2_camera_center", "cylinder", (0.008, 0.001),
                 (0.0045, sy * ZED["baseline"] / 2, 0), ry(math.pi / 2), (0.02, 0.02, 0.05, 1)))
    J.append(Joint("zed2_left_camera_joint", "zed2_camera_center", "zed2_left_camera_frame", "fixed",
                   (0, ZED["baseline"] / 2, 0)))
    J.append(Joint("zed2_right_camera_joint", "zed2_camera_center", "zed2_right_camera_frame", "fixed",
                   (0, -ZED["baseline"] / 2, 0)))
    opt = rz(-math.pi / 2) @ rx(-math.pi / 2)        # REP-103 optical frame (z forward, x right, y down)
    J.append(Joint("zed2_left_optical_joint", "zed2_left_camera_frame", "zed2_left_camera_optical_frame",
                   "fixed", (0, 0, 0), opt))
    J.append(Joint("zed2_imu_joint", "zed2_camera_center", "zed2_imu_link", "fixed", (-0.002, 0.023, -0.002)))
    # mount (simplified envelope): base on the deck and an upright, just in front of the camera
    ux, uy = math.cos(yaw), math.sin(yaw)              # the camera's looking direction on the floor

    def mount_xy(back):
        return ZED["x"] - ux * back, ZED["y"] - uy * back

    add(Part("zed_mount_base", "base_link", "box", (0.022, 0.035, 0.004), (*mount_xy(0.025), DECK_Z + 0.004),
             rz(yaw), rgba=C_PRINT))
    add(Part("zed_mount_upright", "base_link", "box", (0.006, 0.030, (ZED["z"] - 0.022 - DECK_Z) / 2),
             (*mount_xy(0.030), (ZED["z"] - 0.022 + DECK_Z) / 2), rz(yaw), rgba=C_PRINT))
    add(Part("zed_mount_cradle", "zed2_camera_center", "box", (0.016, 0.030, 0.003), (-0.012, 0, -h / 2 - 0.003),
             rgba=C_PRINT))

    # ---------------- elevator: two uprights + rails, 300 mm actuator, carriage (prismatic)
    for k, sy in (("l", 1), ("r", -1)):
        add(Part(f"upright_{k}", "base_link", "box", (0.010, 0.010, 0.300), (0.095, sy * 0.065, DECK_Z + 0.300),
                 rgba=C_ALU, mass=0.12))
        for j, z0 in enumerate((0.38, 0.53)):
            add(Part(f"rail_{k}{j}", "base_link", "mesh", (), (0.1095, sy * 0.065, z0 + 0.075), np.eye(3), C_DARK,
                     "elevator_rail", fallback=(0.0045, 0.0035, 0.075)))
    add(Part("upright_cap", "base_link", "box", (0.012, 0.075, 0.006), (0.095, 0.0, DECK_Z + 0.606), rgba=C_ALU))
    # linear actuator body vertical between the uprights (native long axis = y -> z)
    add(Part("actuator_body", "base_link", "mesh", (), (0.065, 0.0, DECK_Z + 0.196), rx(math.pi / 2), C_DARK,
             "linear_actuator_body", fallback=(0.037, 0.020, 0.196), mass=0.55))
    J.append(Joint("elevator_joint", "base_link", "elevator_carriage", "prismatic",
                   (0.0, 0.0, 0.0), np.eye(3), axis=(0, 0, 1), limits=(0.0, ELEVATOR_STROKE)))
    add(Part("actuator_rod", "elevator_carriage", "mesh", (), (0.065, 0.0, DECK_Z + 0.392 + 0.10), rx(math.pi / 2),
             (0.8, 0.8, 0.82, 1), "linear_actuator_rod", fallback=(0.010, 0.010, 0.16)))
    zc = LOWER_MOUTH_Z
    add(Part("carriage_plate", "elevator_carriage", "box", (0.004, 0.085, 0.120), (0.120, 0.0, zc + 0.075),
             rgba=C_PRINT, mass=0.15))
    for k, sy in (("l", 1), ("r", -1)):
        for j, dz in enumerate((0.0, 0.15)):
            add(Part(f"slider_{k}{j}", "elevator_carriage", "mesh", (), (0.1135, sy * 0.065, zc + dz), np.eye(3), C_DARK,
                     "elevator_slider", fallback=(0.010, 0.004, 0.0145)))
    # two intakes 0.15 m apart: lower = low (down) / middle (up), upper = middle (down) / high (up)
    for name, dz in (("lower", 0.0), ("upper", ELEVATOR_STROKE)):
        z = zc + dz
        add(Part(f"intake_{name}_floor", "elevator_carriage", "box", (0.045, 0.050, 0.002), (INTAKE_X - 0.045, 0, z - 0.028),
                 rgba=C_PRINT))
        for k, sy in (("l", 1), ("r", -1)):
            add(Part(f"intake_{name}_wall_{k}", "elevator_carriage", "box", (0.045, 0.002, 0.028),
                     (INTAKE_X - 0.045, sy * 0.050, z), rgba=C_PRINT))
        add(Part(f"intake_{name}_servo", "elevator_carriage", "mesh", (), (0.150, 0.064, z + 0.036), rz(math.pi / 2),
                 (0.15, 0.25, 0.75, 1), "mg90s_servo", fallback=(0.006, 0.016, 0.017)))
        J.append(Joint(f"intake_{name}_flap_joint", "elevator_carriage", f"intake_{name}_flap", "revolute",
                       (0.150, 0.0, z + 0.030), np.eye(3), axis=(0, 1, 0), limits=(-0.2, 1.6)))
        add(Part(f"intake_{name}_flap_paddle", f"intake_{name}_flap", "box", (0.002, 0.045, 0.026), (0.0, 0, -0.026),
                 rgba=(0.95, 0.55, 0.1, 1)))

    # ---------------- bean path: chute -> separator (servo gate) -> two bins -> rear doors
    add(Part("chute", "base_link", "box", (0.060, 0.025, 0.002), (0.030, 0.0, 0.300), ry(math.radians(35)),
             rgba=(0.85, 0.85, 0.88, 0.6)))
    add(Part("separator_funnel", "base_link", "box", (0.035, 0.035, 0.030), (-0.050, 0.0, DECK_Z + 0.040),
             rgba=(0.85, 0.85, 0.88, 0.5)))
    add(Part("separator_servo", "base_link", "mesh", (), (-0.050, 0.0, DECK_Z - 0.030), rz(0), (0.15, 0.25, 0.75, 1),
             "mg90s_servo", fallback=(0.016, 0.006, 0.017)))
    J.append(Joint("separator_joint", "base_link", "separator_gate", "revolute", (-0.050, 0.0, DECK_Z - 0.006),
                   np.eye(3), axis=(1, 0, 0), limits=(-0.9, 0.9)))
    add(Part("separator_gate_vane", "separator_gate", "box", (0.030, 0.002, 0.030), (0, 0, -0.030),
             rgba=(0.95, 0.55, 0.1, 1)))
    for k, sy in (("left", 1), ("right", -1)):
        add(Part(f"bin_{k}_floor", "base_link", "box", (0.075, 0.048, 0.002), (-0.115, sy * 0.055, PLATE_Z + 0.025),
                 ry(math.radians(-8)), rgba=(0.85, 0.85, 0.88, 0.7)))
        add(Part(f"bin_{k}_wall", "base_link", "box", (0.075, 0.002, 0.050), (-0.115, sy * 0.105, PLATE_Z + 0.060),
                 rgba=(0.85, 0.85, 0.88, 0.5)))
    add(Part("bin_divider", "base_link", "box", (0.075, 0.002, 0.055), (-0.115, 0.0, PLATE_Z + 0.060),
             rgba=(0.85, 0.85, 0.88, 0.6)))
    # benefit doors at the rear. benefit2 = robot LEFT bin, benefit1 = robot RIGHT bin (sorting.yaml)
    for door, sy in (("benefit2", 1), ("benefit1", -1)):
        J.append(Joint(f"door_{door}_joint", "base_link", f"door_{door}", "revolute",
                       (-0.196, sy * 0.055, PLATE_Z + 0.110), np.eye(3), axis=(0, 1, 0), limits=(-1.7, 0.0)))
        add(Part(f"door_{door}_flap", f"door_{door}", "box", (0.002, 0.047, 0.045), (0, 0, -0.045),
                 rgba=(0.85, 0.12, 0.12, 1) if sy > 0 else (0.12, 0.25, 0.85, 1)))
        add(Part(f"door_{door}_servo", "base_link", "mesh", (), (-0.180, sy * 0.115, PLATE_Z + 0.110), rz(math.pi / 2),
                 (0.15, 0.25, 0.75, 1), "mg90s_servo", fallback=(0.006, 0.016, 0.017)))

    # ---------------- C920s: separator (looks down into the funnel), benefits (rear, boxes)
    J.append(Joint("cam_separator_joint", "base_link", "cam_separator", "fixed", (-0.050, 0.0, DECK_Z + 0.150),
                   ry(math.pi / 2)))
    J.append(Joint("cam_benefits_joint", "base_link", "cam_benefits", "fixed", (-0.190, 0.0, DECK_Z + 0.090),
                   rz(math.pi) @ ry(math.radians(30))))
    for cam in ("cam_separator", "cam_benefits"):
        add(Part(f"{cam}_c920", cam, "box", (0.022, 0.047, 0.015), (-0.022, 0, 0), rgba=(0.08, 0.08, 0.08, 1), mass=0.16))
        add(Part(f"{cam}_lens", cam, "cylinder", (0.008, 0.002), (0.001, 0, 0), ry(math.pi / 2), (0.05, 0.05, 0.1, 1)))
    add(Part("cam_separator_post", "base_link", "box", (0.004, 0.012, 0.075), (-0.010, 0.0, DECK_Z + 0.075), rgba=C_ALU))
    add(Part("cam_benefits_post", "base_link", "box", (0.006, 0.012, 0.045), (-0.165, 0.0, DECK_Z + 0.045), rgba=C_ALU))
    return P, J


# ------------------------------------------------------------------ mesh lookup
def find_mesh_dir() -> Optional[Path]:
    env = os.environ.get("LARC_MESH_DIR")
    if env and Path(env).is_dir():
        return Path(env)
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("larc_description")) / "meshes"
        if p.is_dir():
            return p
    except Exception:  # noqa: BLE001 - not in a ROS environment
        pass
    here = Path(__file__).resolve()
    for up in here.parents:
        p = up / "larc_description" / "meshes"
        if p.is_dir():
            return p
        p = up / "src" / "larc_description" / "meshes"
        if p.is_dir():
            return p
    return None


def _fmt(v):
    return " ".join(f"{float(x):.6g}" for x in v)


# ------------------------------------------------------------------ MJCF
ROBOT_GEOM_GROUP = 3      # excluded from the ToF ray casts


def mjcf_robot(mesh_dir: Optional[Path] = None, cam=None, use_meshes: bool = True):
    """(asset_xml, body_xml): the robot as one mocap body "robot" with jointed children
    (wheels, elevator carriage, intake flaps, separator gate, doors). The ZED cameras keep the
    validated names zed_left / zed_right and the CameraModel extrinsics."""
    parts, joints = build()
    mesh_dir = mesh_dir if mesh_dir is not None else (find_mesh_dir() if use_meshes else None)
    have = set()
    if mesh_dir is not None:
        have = {p.stem for p in Path(mesh_dir).glob("*.stl")}
    used_meshes = sorted({p.mesh for p in parts if p.kind == "mesh" and p.mesh in have})
    assets = "".join(f'<mesh name="m_{m}" file="{(Path(mesh_dir) / (m + ".stl")).as_posix()}" scale="0.001 0.001 0.001"/>'
                     for m in used_meshes)
    jmap = {j.child: j for j in joints}

    def body_world(name):
        """Pose of a link in base_link."""
        if name == "base_link":
            return np.zeros(3), np.eye(3)
        j = jmap[name]
        p, R = body_world(j.parent)
        return p + R @ np.asarray(j.pos, float), R @ j.R

    # MJCF tree: base_link geoms in "robot"; moving links as child bodies with joints;
    # fixed links are folded into their (moving or base) ancestor.
    def moving_ancestor(name):
        while name != "base_link":
            j = jmap[name]
            if j.kind != "fixed":
                return name
            name = j.parent
        return "base_link"

    def geom_xml(p: Part, frame_link):
        pl, Rl = body_world(p.body)
        pf, Rf = body_world(frame_link)
        pos = Rf.T @ (pl + Rl @ np.asarray(p.pos, float) - pf)
        R = Rf.T @ Rl @ p.R
        q = R_to_quat_wxyz(R)
        rgba = _fmt(p.rgba)
        common = f'name="{p.name}" pos="{_fmt(pos)}" quat="{_fmt(q)}" rgba="{rgba}" group="{ROBOT_GEOM_GROUP}"'
        if p.kind == "mesh" and p.mesh in have:
            return f'<geom type="mesh" mesh="m_{p.mesh}" {common}/>'
        if p.kind == "mesh":
            fb = p.fallback or (0.01, 0.01, 0.01)
            if len(fb) == 2:
                return f'<geom type="cylinder" size="{_fmt(fb)}" {common}/>'
            return f'<geom type="box" size="{_fmt(fb)}" {common}/>'
        if p.kind == "cylinder":
            return f'<geom type="cylinder" size="{_fmt(p.size)}" {common}/>'
        return f'<geom type="box" size="{_fmt(p.size)}" {common}/>'

    children = {}
    for j in joints:
        if j.kind != "fixed":
            children.setdefault(moving_ancestor(j.parent), []).append(j)

    def body_xml(link):
        out = []
        for p in parts:
            if moving_ancestor(p.body) == link:
                out.append(geom_xml(p, link))
        for j in children.get(link, []):
            pc, Rc = body_world(j.child)
            pp, Rp = body_world(link)
            pos = Rp.T @ (pc - pp)
            q = R_to_quat_wxyz(Rp.T @ Rc)
            axis = j.R.T @ np.asarray(j.axis, float)
            jt = {"continuous": "hinge", "revolute": "hinge", "prismatic": "slide"}[j.kind]
            rng = f' range="{j.limits[0]:.4f} {j.limits[1]:.4f}" limited="true"' if j.kind != "continuous" else ""
            out.append(f'<body name="{j.child}" pos="{_fmt(pos)}" quat="{_fmt(q)}">'
                       f'<joint name="{j.name}" type="{jt}" axis="{_fmt(axis)}"{rng}/>'
                       + body_xml(j.child) + "</body>")
        return "".join(out)

    inner = body_xml("base_link")
    if cam is not None:
        inner += zed_cameras_mjcf(cam)
    # benefits (rear) camera: looks backwards, 30 deg down
    inner += ('<camera name="cam_benefits" pos="-0.191 0 0.296" xyaxes="0 1 0 -0.5 0 0.866" fovy="43"/>'
              '<camera name="robot_chase" pos="-0.9 -0.7 0.75" xyaxes="0.62 -0.78 0 0.3 0.24 0.92" fovy="45"/>')
    body = f'<body name="robot" mocap="true" pos="0 0 0">{inner}</body>'
    return assets, body


def zed_cameras_mjcf(cam) -> str:
    """MuJoCo <camera> pair for a vision.CameraModel (left lens at cam.x / cam.y, any pitch / yaw)."""
    R = cam.R_robot_cam()
    xy = _fmt(np.concatenate([R[:, 0], R[:, 1]]))
    a = math.radians(getattr(cam, "yaw_deg", 0.0))
    rx_, ry_ = cam.x + math.sin(a) * cam.baseline, cam.y - math.cos(a) * cam.baseline
    return (f'<camera name="zed_left" pos="{cam.x:.4f} {cam.y:.4f} {cam.z:.4f}" xyaxes="{xy}" fovy="{cam.fovy_deg}"/>'
            f'<camera name="zed_right" pos="{rx_:.4f} {ry_:.4f} {cam.z:.4f}" xyaxes="{xy}" fovy="{cam.fovy_deg}"/>')


def lookat_xyaxes(pos, target, up=(0, 0, 1)):
    """MuJoCo camera xyaxes for a camera at pos looking at target."""
    f = np.asarray(target, float) - np.asarray(pos, float)
    f /= np.linalg.norm(f)
    u = np.asarray(up, float)
    if abs(f @ u) > 0.99:
        u = np.array([1.0, 0, 0])
    x = np.cross(f, u)
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    return _fmt(np.concatenate([x, y]))


def mjcf_standalone(mesh_dir: Optional[Path] = None) -> str:
    """The robot alone on a floor (for viewing / renders / tests)."""
    from .vision import zed_camera
    cam = zed_camera(ZED["x"], ZED["y"], ZED["z"], ZED["pitch_deg"], ZED["yaw_deg"])
    assets, body = mjcf_robot(mesh_dir, cam)
    views = {"front_left": (1.55, 1.15, 1.05), "rear_right": (-1.55, -1.15, 1.05), "side": (0.0, -2.1, 0.45),
             "top": (0.0, 0.0, 2.6), "front": (2.0, 0.0, 0.55)}
    cams = "".join(f'<camera name="{n}" pos="{_fmt(p)}" xyaxes="{lookat_xyaxes(p, (0, 0, 0.42))}" fovy="40"/>'
                   for n, p in views.items())
    return f"""<mujoco model="larc_robot">
  <compiler angle="radian"/>
  <visual><global offwidth="1600" offheight="1200"/><quality shadowsize="2048"/><headlight ambient="0.3 0.3 0.3" diffuse="0.2 0.2 0.2"/></visual>
  <asset>{assets}
    <texture name="grid" type="2d" builtin="checker" rgb1="0.93 0.93 0.91" rgb2="0.85 0.85 0.83" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
  </asset>
  <default><geom contype="0" conaffinity="0"/></default>
  <worldbody>
    <light pos="0.6 -0.6 2.0" dir="-0.3 0.3 -1" diffuse="0.55 0.55 0.55" castshadow="true"/>
    <light pos="-0.8 0.8 2.0" dir="0.4 -0.4 -1" diffuse="0.25 0.25 0.25"/>
    <geom name="floor" type="plane" size="2 2 0.1" material="grid"/>
    {cams}
    {body}
  </worldbody>
</mujoco>"""


# ------------------------------------------------------------------ URDF / Xacro
def _inertial(mass, size=(0.05, 0.05, 0.05)):
    m = max(mass, 0.01)
    a, b, c = size
    ixx, iyy, izz = m * (b * b + c * c) / 3, m * (a * a + c * c) / 3, m * (a * a + b * b) / 3
    return (f'<inertial><mass value="{m:.4f}"/><inertia ixx="{ixx:.3e}" ixy="0" ixz="0" iyy="{iyy:.3e}" '
            f'iyz="0" izz="{izz:.3e}"/></inertial>')


def urdf(xacro: bool = False, package: str = "larc_description") -> str:
    parts, joints = build()
    links = ["base_link"] + [j.child for j in joints]
    by_link = {ln: [p for p in parts if p.body == ln] for ln in links}
    materials = {}

    def mat(rgba):
        key = tuple(round(float(x), 3) for x in rgba)
        if key not in materials:
            materials[key] = f"mat_{len(materials)}"
        return materials[key]

    def geom(p: Part):
        if p.kind == "mesh":
            return f'<mesh filename="package://{package}/meshes/{p.mesh}.stl" scale="0.001 0.001 0.001"/>'
        if p.kind == "cylinder":
            return f'<cylinder radius="{p.size[0]:.5f}" length="{2 * p.size[1]:.5f}"/>'
        return f'<box size="{_fmt(2 * np.asarray(p.size))}"/>'

    body = []
    for ln in links:
        vis = []
        mass = 0.0
        for p in by_link[ln]:
            rpy = R_to_rpy(p.R)
            vis.append(f'<visual name="{p.name}"><origin xyz="{_fmt(p.pos)}" rpy="{_fmt(rpy)}"/>'
                       f'<geometry>{geom(p)}</geometry><material name="{mat(p.rgba)}"/></visual>')
            mass += p.mass
        coll = ""
        if ln == "base_link":
            coll = ('<collision><origin xyz="0 0 0.14" rpy="0 0 0"/><geometry><box size="0.40 0.40 0.13"/>'
                    '</geometry></collision>')
            mass = max(mass, 4.5)
        inert = _inertial(mass, (0.2, 0.2, 0.1)) if (mass > 0 or ln == "base_link") else ""
        body.append(f'  <link name="{ln}">' + "".join(vis) + coll + inert + "</link>")
    zed_joint_xacro = None
    for j in joints:
        rpy = R_to_rpy(j.R)
        origin = f'<origin xyz="{_fmt(j.pos)}" rpy="{_fmt(rpy)}"/>'
        if xacro and j.name == "zed2_camera_center_joint":
            origin = ('<origin xyz="${zed_x} ${zed_y} ${zed_z}" '
                      'rpy="0 ${zed_pitch_deg*pi/180} ${zed_yaw_deg*pi/180}"/>')
            zed_joint_xacro = True
        s = f'  <joint name="{j.name}" type="{j.kind}"><parent link="{j.parent}"/><child link="{j.child}"/>{origin}'
        if j.kind != "fixed":
            s += f'<axis xyz="{_fmt(j.axis)}"/>'
        if j.kind in ("revolute", "prismatic"):
            s += f'<limit lower="{j.limits[0]:.4f}" upper="{j.limits[1]:.4f}" effort="10" velocity="1"/>'
        s += "</joint>"
        body.append(s)
    mats = "".join(f'  <material name="{n}"><color rgba="{_fmt(k)}"/></material>\n' for k, n in materials.items())
    head = '<?xml version="1.0"?>\n'
    if xacro:
        assert zed_joint_xacro
        head += ('<robot name="larc_coffee_robot" xmlns:xacro="http://www.ros.org/wiki/xacro">\n'
                 '  <!-- Generated by tools/gen_robot_model.py from larc_core/robot_model.py - edit that file. -->\n'
                 + "".join(f'  <xacro:arg name="zed_{k}" default="{ZED[k]}"/>\n' for k in ZED_ARGS)
                 + "".join(f'  <xacro:property name="zed_{k}" value="$(arg zed_{k})"/>\n' for k in ZED_ARGS))
    else:
        head += ('<robot name="larc_coffee_robot">\n'
                 '  <!-- Generated by tools/gen_robot_model.py from larc_core/robot_model.py - edit that file. -->\n')
    return head + mats + "\n".join(body) + "\n</robot>\n"
