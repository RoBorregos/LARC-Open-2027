"""True robot motion and its imperfect sensors: wheel odometry with slip and
scale error, gyro with bias, IMU roll/pitch, chassis pitch from acceleration and
floor waviness, VL53L1X ToFs (ray cast in MuJoCo)."""
from __future__ import annotations

from dataclasses import dataclass
import math

import mujoco
import numpy as np

from .localizer import wrap


@dataclass
class ErrorModel:
    odo_scale_x_sd: float = 0.01        # residual per-axis scale error after calibration
    odo_scale_y_sd: float = 0.03
    strafe_slip_mean: float = 0.05      # true sideways motion is ~5 % less than the wheels say
    slip_walk: float = 0.02             # slowly varying extra slip (load, floor)
    odo_noise: float = 0.004            # m/s white noise (encoder quantisation)
    gyro_bias_sd: float = math.radians(0.15)    # deg/s before ZUPT
    gyro_bias_walk: float = math.radians(0.002)
    gyro_noise: float = math.radians(0.05)
    imu_tilt_noise: float = math.radians(0.1)
    imu_tilt_bias_sd: float = math.radians(0.1)
    pitch_per_accel: float = math.radians(0.8)  # rad per m/s^2 (suspension / wheel compliance)
    floor_wave: float = math.radians(0.3)       # +-5 mm over ~1 m of floor
    cam_pitch_err_sd: float = math.radians(0.15)  # residual extrinsic calibration error
    cam_yaw_err_sd: float = math.radians(0.15)
    cam_height_err_sd: float = 0.002
    tof_noise: float = 0.005
    tof_edge_jitter: float = 0.003
    latency_s: float = 0.07
    # A spin that is not about base_link: the robot turns about this point (body frame, m) and the
    # wheel encoders do not see it (slip). Zero = turns exactly on its axis.
    spin_center: tuple = (0.0, 0.0)
    zed_track_noise: float = 0.001      # ZED SDK positional tracking jitter (m, per pose)


class SimRobot:
    TOFS = {  # name: (x, y, z, yaw) in the robot frame
        "front_left": (0.20, 0.10, 0.07, 0.0),
        "front_right": (0.20, -0.10, 0.07, 0.0),
        "rear_left": (-0.20, 0.10, 0.07, math.pi),
        "rear_right": (-0.20, -0.10, 0.07, math.pi),
    }

    def __init__(self, pose, em: ErrorModel, rng: np.random.Generator, a_max=0.8, alpha_max=2.0):
        self.x, self.y, self.th = pose
        self.v = np.zeros(2)            # wheel-implied body velocity (what encoders see)
        self.w = 0.0
        self.em, self.rng = em, rng
        self.a_max, self.alpha_max = a_max, alpha_max
        self.sx = 1 + rng.normal(0, em.odo_scale_x_sd)
        self.sy = 1 + rng.normal(0, em.odo_scale_y_sd)
        self.slip = em.strafe_slip_mean
        self.gbias = rng.normal(0, em.gyro_bias_sd)
        self.tilt_bias = rng.normal(0, em.imu_tilt_bias_sd, 2)
        self.wave_phase = rng.uniform(0, 2 * math.pi, 4)
        self.acc = np.zeros(2)
        self.pitch = self.roll = 0.0

    def step(self, dt, cmd_v, cmd_w):
        dv = np.asarray(cmd_v) - self.v
        n = np.linalg.norm(dv)
        lim = self.a_max * dt
        if n > lim:
            dv *= lim / n
        self.acc = dv / dt
        self.v = self.v + dv
        dw = np.clip(cmd_w - self.w, -self.alpha_max * dt, self.alpha_max * dt)
        self.w += dw
        self.slip = np.clip(self.slip + self.rng.normal(0, self.em.slip_walk * math.sqrt(dt)), 0.0, 0.15)
        # true body motion: wheels slip sideways, plus small scale errors
        vbx = self.v[0] / self.sx
        vby = self.v[1] * (1 - self.slip) / self.sy
        rcx, rcy = self.em.spin_center
        vbx, vby = vbx + self.w * rcy, vby - self.w * rcx
        c, s = math.cos(self.th), math.sin(self.th)
        self.x += (c * vbx - s * vby) * dt
        self.y += (s * vbx + c * vby) * dt
        self.th = wrap(self.th + self.w * dt)
        self.gbias += self.rng.normal(0, self.em.gyro_bias_walk * math.sqrt(dt))
        k, ph = self.em.pitch_per_accel, self.wave_phase
        wave = self.em.floor_wave
        self.pitch = k * self.acc[0] + wave * math.sin(2 * math.pi * self.x / 1.1 + ph[0]) * math.cos(
            2 * math.pi * self.y / 1.3 + ph[1])
        self.roll = -k * self.acc[1] + wave * math.sin(2 * math.pi * self.y / 0.9 + ph[2]) * math.cos(
            2 * math.pi * self.x / 1.2 + ph[3])

    # ---- sensors ----
    def odometry(self, dt):
        """Body-frame displacement the encoders report."""
        n = self.rng.normal(0, self.em.odo_noise, 2)
        return (self.v[0] + n[0]) * dt, (self.v[1] + n[1]) * dt

    def gyro(self):
        return self.w + self.gbias + self.rng.normal(0, self.em.gyro_noise)

    def imu_tilt(self):
        n = self.rng.normal(0, self.em.imu_tilt_noise, 2)
        return self.pitch + self.tilt_bias[0] + n[0], self.roll + self.tilt_bias[1] + n[1]

    @property
    def pose(self):
        return np.array([self.x, self.y, self.th])

    def tof(self, model, data, robot_body_id, max_range=4.0, geomgroup=None):
        """geomgroup: MuJoCo geom-group mask (6 x uint8); pass one with group 3 off so the rays
        ignore every robot geom (bodyexclude only covers the robot's root body)."""
        out = {}
        geomid = np.zeros(1, dtype=np.int32)
        c, s = math.cos(self.th), math.sin(self.th)
        for name, (sx, sy, sz, syaw) in self.TOFS.items():
            # the real footprint is a cone: its 50 % edge response wanders by a few mm
            sy_ = sy + self.rng.normal(0, self.em.tof_edge_jitter)
            p = np.array([self.x + c * sx - s * sy_, self.y + s * sx + c * sy_, sz])
            d = np.array([math.cos(self.th + syaw), math.sin(self.th + syaw), 0.0])
            dist = mujoco.mj_ray(model, data, p, d, geomgroup, 1, robot_body_id, geomid)
            if dist < 0 or dist > max_range:
                out[name] = None
            else:
                out[name] = dist + self.rng.normal(0, self.em.tof_noise)
        return out
