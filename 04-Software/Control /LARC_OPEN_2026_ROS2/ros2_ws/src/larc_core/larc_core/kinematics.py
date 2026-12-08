"""X-drive omni kinematics, the single convention shared by the firmware and the Jetson.

Wheel order (pins.h / Drive.cpp): 0 = M1 UL, 1 = M2 UR, 2 = M3 LL, 3 = M4 LR.
Wheel angles (DriveConfig.h Kinematics): 135, 45, -135, -45 deg.

The original firmware drives the wheels with OmniMotors::ComputeXYW(vx, vy, -omega):
    w_i = cos(a_i) vx + sin(a_i) vy - omega
and that is the convention that was proven on the robot in closed loop (each motor's
inversion flag makes a positive command and a positive encoder count agree). Its two
odometry formulas do NOT match it (Drive::updateNoBNO uses -d1+d2+d3-d4 with half the scale,
OdometryEKF uses vx = w1+w2+w3+w4), see docs/HARDWARE_MAP.md. Here the forward kinematics is
the exact pseudo-inverse of the inverse kinematics, so commanded and measured motion agree by
construction; verify the signs once with WebUI -> Component Tests -> Omni jog.

firmware/include/Kinematics.h implements the same maths in C++ (firmware/test/test_native checks it against
vectors generated from this file by tools/gen_golden.py).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

WHEEL_NAMES = ("ul", "ur", "ll", "lr")


@dataclass
class OmniConfig:
    angles_deg: tuple = (135.0, 45.0, -135.0, -45.0)
    wheel_diameter: float = 0.109        # firmware value; the CAD omni wheel is 96 mm: calibrate
    rot_radius: float = 0.2121           # wheel contact radius about the centre (0.15 * sqrt 2)
    ppr: tuple = (475.0, 482.0, 495.0, 475.0)    # encoder counts per wheel revolution (Drive.cpp)
    max_rpm: float = 120.0               # WheelPID kMaxRpm
    # per-axis calibration gains (WebUI odometry calibration writes these)
    scale_x: float = 1.0
    scale_y: float = 1.0
    scale_w: float = 1.0
    sign: tuple = field(default_factory=lambda: (1, 1, 1, 1))   # encoder sign fix-ups, verify on robot

    @property
    def A(self):
        """4x3: wheel surface speed = A @ (vx, vy, wz)."""
        a = np.radians(self.angles_deg)
        return np.stack([np.cos(a), np.sin(a), -self.rot_radius * np.ones(4)], axis=1)


def inverse(vx: float, vy: float, wz: float, cfg: OmniConfig = OmniConfig()) -> np.ndarray:
    """Body twist (m/s, m/s, rad/s) -> wheel RPM targets, scaled down together to max_rpm."""
    v = cfg.A @ np.array([vx, vy, wz])
    rpm = v / (math.pi * cfg.wheel_diameter) * 60.0
    m = float(np.max(np.abs(rpm)))
    if m > cfg.max_rpm:
        rpm *= cfg.max_rpm / m
    return rpm


def forward(wheel_dist: np.ndarray, cfg: OmniConfig = OmniConfig()) -> np.ndarray:
    """Wheel surface displacements (m) -> body displacement (dx, dy, dth). Exact pseudo-inverse
    of `inverse` (A^T A = diag(2, 2, 4 r^2) for the symmetric X layout)."""
    d = np.asarray(wheel_dist, float) * np.asarray(cfg.sign, float)
    b = np.linalg.pinv(cfg.A) @ d
    return np.array([b[0] * cfg.scale_x, b[1] * cfg.scale_y, b[2] * cfg.scale_w])


def ticks_to_dist(ticks, cfg: OmniConfig = OmniConfig()) -> np.ndarray:
    return np.asarray(ticks, float) / np.asarray(cfg.ppr, float) * math.pi * cfg.wheel_diameter


class WheelOdometry:
    """Integrates encoder tick deltas into body-frame displacement for the EKF."""

    def __init__(self, cfg: OmniConfig = OmniConfig()):
        self.cfg = cfg
        self.prev = None

    def update(self, ticks) -> tuple[float, float, float]:
        ticks = np.asarray(ticks, np.int64)
        if self.prev is None:
            self.prev = ticks
            return 0.0, 0.0, 0.0
        dt = ticks - self.prev
        # 32-bit wrap
        dt = (dt + 2 ** 31) % 2 ** 32 - 2 ** 31
        self.prev = ticks
        dx, dy, dth = forward(ticks_to_dist(dt, self.cfg), self.cfg)
        return float(dx), float(dy), float(dth)
