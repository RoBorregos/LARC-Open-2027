"""Manual teleop with heading lock (ROS-free; used by mission_node and the WebUI mock backend).

Input is a body-frame Twist-like command (vx, vy in m/s, wz in rad/s), e.g. from the WebUI keys:
W/S = +-vx, A/D = +-vy (holonomic strafe), Q/E = +-wz (CCW / CW).

  wz != 0   spin as commanded, heading lock RELEASED
  wz == 0   translate; the heading lock holds the latched yaw with a PID loop on the yaw error
            (derivative on the measured yaw rate; clamped integral, reset on every relatch)
  all zero  stop (no in-place servoing, so the robot does not hunt while parked)

The lock latches when translation starts (or when the yaw source changes) and, after a Q/E release,
once the robot has stopped turning (|yaw rate| < settle_rate or settle_timeout_s), so it holds the
heading where the robot actually ended up instead of snapping back over the spin-down overshoot.
A short pause between key presses keeps the old target (relatch_idle_s) so tapping keys does not
accumulate drift. Inputs older than deadman_s are treated as zero (browser closed, network loss).
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import threading

from .localizer import wrap


@dataclass
class TeleopConfig:
    max_lin: float = 0.5           # m/s clamp on the input
    max_spin: float = 2.0          # rad/s clamp on Q/E
    kp: float = 2.5                # 1/s, same gain as MissionCore._control
    kd: float = 0.15               # s, damping on the measured yaw rate
    ki: float = 2.0                # 1/s^2, removes the steady error from a constant drift (wheel imbalance)
    i_max: float = 0.3             # rad*s, integral clamp (ki * i_max = max integral rate)
    i_band_deg: float = 8.0        # integrate only near the target (no windup from a bump or a relatch)
    max_corr: float = 0.8          # rad/s, correction limit (as MissionCore._control)
    deadband_deg: float = 0.3
    deadman_s: float = 0.3
    relatch_idle_s: float = 1.0
    settle_rate: float = 0.05      # rad/s: spin-down finished
    settle_timeout_s: float = 0.8


def axes_to_twist(fx: float, fy: float, spin: float, speed: float, spin_speed: float):
    """Key axes in [-1, 1] -> (vx, vy, wz). Diagonals (W+D) are normalised so they are not faster."""
    fx, fy, spin = (max(-1.0, min(1.0, float(a))) for a in (fx, fy, spin))
    n = math.hypot(fx, fy)
    if n > 1.0:
        fx, fy = fx / n, fy / n
    return fx * speed, fy * speed, spin * spin_speed


class HeadingLockTeleop:
    IDLE, HOLD, SPIN, SETTLE, NO_YAW = "idle", "locked", "spinning", "settling", "no_yaw"

    def __init__(self, cfg: TeleopConfig | None = None):
        self.cfg = cfg or TeleopConfig()
        self._lock = threading.Lock()
        self.reset()

    def reset(self):
        with self._lock:
            self._in = (0.0, 0.0, 0.0)
            self._t_in = None
        self.target = None
        self.source = None
        self.state = self.IDLE
        self._t_move = None
        self._t_spin_end = None
        self._t_step = None
        self._i = 0.0
        self.yaw = None
        self.out = (0.0, 0.0, 0.0)

    def set_input(self, t: float, vx: float, vy: float, wz: float):
        c = self.cfg
        cl = lambda v, m: max(-m, min(m, float(v)))  # noqa: E731
        with self._lock:
            self._in = (cl(vx, c.max_lin), cl(vy, c.max_lin), cl(wz, c.max_spin))
            self._t_in = t

    def input(self, t: float):
        with self._lock:
            if self._t_in is None or t - self._t_in > self.cfg.deadman_s:
                return 0.0, 0.0, 0.0
            return self._in

    def step(self, t: float, yaw: float | None, yaw_rate: float | None = None, source: str = "",
             t_ctl: float | None = None) -> tuple:
        """t: the set_input clock (wall time: deadman, pause between key taps). t_ctl: the robot clock
        for the loop dynamics (integral, spin-down timeout); defaults to t. Returns (vx, vy, wz)."""
        c = self.cfg
        vx, vy, wz = self.input(t)
        tc = t if t_ctl is None else t_ctl
        dt = 0.0 if self._t_step is None else min(max(tc - self._t_step, 0.0), 0.1)
        self._t_step = tc
        self.yaw = yaw
        prev_target = self.target
        moving = abs(vx) > 1e-6 or abs(vy) > 1e-6
        if source != self.source:                  # localization <-> gyro: different zero, relatch
            self.source, self.target = source, None
        if abs(wz) > 1e-6:                         # Q / E: free rotation
            self.state, self.target, self._t_spin_end = self.SPIN, None, None
            self._t_move = t
            self.out = (vx, vy, wz)
            return self.out
        if self.state == self.SPIN:
            self.state, self._t_spin_end = self.SETTLE, tc
        if self.state == self.SETTLE:
            settled = (yaw_rate is None or abs(yaw_rate) < c.settle_rate or
                       tc - self._t_spin_end >= c.settle_timeout_s)
            if not settled:
                self.out = (vx, vy, 0.0)           # let it spin down, no correction yet
                return self.out
            self.state = self.HOLD if moving else self.IDLE
            if yaw is not None:
                self.target = yaw                  # the heading the robot actually stopped at
        if not moving:
            if self.target is not None and self._t_move is not None and t - self._t_move > c.relatch_idle_s:
                self.target = None
            self.state = self.IDLE
            self.out = (0.0, 0.0, 0.0)
            return self.out
        self._t_move = t
        if yaw is None:
            self.state, self.target = self.NO_YAW, None
            self.out = (vx, vy, 0.0)
            return self.out
        if self.target is None:
            self.target = yaw
        if self.target is not prev_target:         # new latch: forget the old integral
            self._i = 0.0
        self.state = self.HOLD
        err = wrap(self.target - yaw)
        rate = yaw_rate or 0.0
        in_band = abs(err) < math.radians(c.deadband_deg) and abs(rate) < c.settle_rate
        if not in_band and abs(err) < math.radians(c.i_band_deg):
            self._i = max(-c.i_max, min(c.i_max, self._i + err * dt))
        w = (0.0 if in_band else c.kp * err - c.kd * rate) + c.ki * self._i
        self.out = (vx, vy, max(-c.max_corr, min(c.max_corr, w)))
        return self.out

    def status(self) -> dict:
        d = lambda a: None if a is None else round(math.degrees(a), 2)  # noqa: E731
        err = None if self.target is None or self.yaw is None else wrap(self.target - self.yaw)
        return {"lock": self.state, "target_deg": d(self.target), "yaw_deg": d(self.yaw), "error_deg": d(err),
                "source": self.source, "cmd": [round(v, 3) for v in self.out]}


class ManualDrive:
    """Heading-locked teleop fed from a mission Observation: localization yaw while it is tracking,
    otherwise the integrated (bias-corrected) gyro, kept continuous across the switch."""

    def __init__(self, cfg: TeleopConfig | None = None):
        self.teleop = HeadingLockTeleop(cfg)
        self.gyro_yaw = 0.0
        self._t_obs = None

    def set_input(self, t, vx, vy, wz):
        self.teleop.set_input(t, vx, vy, wz)

    def reset(self):
        self.teleop.reset()
        self._t_obs = None           # do not integrate the gyro over the time we were not called

    def command(self, obs, t_now: float) -> tuple:
        """obs: larc_core.mission.Observation (t, pose, yaw_rate, loc_state). t_now: the set_input clock."""
        if self._t_obs is not None:
            self.gyro_yaw = wrap(self.gyro_yaw + obs.yaw_rate * max(obs.t - self._t_obs, 0.0))
        self._t_obs = obs.t
        if obs.loc_state == "tracking":
            yaw, src = float(obs.pose[2]), "localization"
            self.gyro_yaw = yaw                    # a later fallback starts from the fused yaw
        else:
            yaw, src = self.gyro_yaw, "gyro"
        return self.teleop.step(t_now, yaw, obs.yaw_rate, src, t_ctl=obs.t)

    def status(self) -> dict:
        return self.teleop.status()
