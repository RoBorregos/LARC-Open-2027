"""LocalizationCore: the validated estimator from the MuJoCo study (sim/run.py), with the
simulator taken out. One instance holds the EKF and everything around it:

- prediction from wheel odometry + gyro yaw rate, with ZUPT gyro-bias calibration;
- delayed camera line-map fixes (history replay keeps the ToF updates made since capture);
- online camera roll/pitch/height ("tilt") calibration carried as nuisance parameters;
- odometry gain (wheel scale / strafe slip) estimation inside the EKF;
- front-ToF x / yaw fixes on the tree bases and y fixes from base side-edge crossings;
- global start-sector initialisation (precision x coverage) + disambiguation.

The ROS node (larc_nodes/localization_node.py), the headless pipeline (pipeline.py) and the
unit tests all drive this one class, so the ROS port runs exactly the validated maths.

Frames: field frame = map (x towards the trees, y left, origin at the outer corner of the
processing side); robot frame = base_link (x forward, y left). Detections are floor points
in the robot *yaw* frame (camera tilt already removed with the IMU roll/pitch).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional

import numpy as np

from .field_geometry import tree_center_y, tree_front_x
from .localizer import EKF, Coverage, LineMap, init_from_hypotheses, match_lines, se2_compose, wrap
from .vision import CameraModel, FloorProjector
from .world import (SIM_FIELD, TREE_BASE, base_contact_segments, base_corner_stubs, centerline_segments,
                    perimeter_inner_edges, processing_center)

AMBIG_MARGIN = 50.0      # init score gap below which the runner-up start sector is re-checked

# Front ToF positions in base_link (x, y). Real: TCA9548A ch2 = FL, ch0 = FR (pins.h).
FRONT_TOFS = {"front_left": (0.20, 0.10), "front_right": (0.20, -0.10)}


@dataclass
class Detection:
    """Floor points from one ZED left frame, robot yaw frame (metres) + 1-sigma (metres)."""
    pts: np.ndarray            # tape centre points
    sigma: np.ndarray
    epts: np.ndarray           # one-sided tape edges (perimeter next to the venue floor)
    esigma: np.ndarray
    bpts: np.ndarray = None    # tree-base floor contact line
    bsig: np.ndarray = None
    cpts: np.ndarray = None    # tree-base front corners
    csig: np.ndarray = None

    def __post_init__(self):
        z2, z1 = np.zeros((0, 2)), np.zeros(0)
        for a in ("pts", "epts", "bpts", "cpts"):
            v = getattr(self, a)
            setattr(self, a, z2 if v is None else np.asarray(v, float).reshape(-1, 2))
        for a in ("sigma", "esigma", "bsig", "csig"):
            v = getattr(self, a)
            setattr(self, a, z1 if v is None else np.asarray(v, float).reshape(-1))

    @property
    def n_points(self):
        return len(self.pts) + len(self.epts) + len(self.bpts)

    @classmethod
    def from_tape(cls, d):
        """From a vision.TapeDetection (optionally carrying bpts/cpts attributes)."""
        return cls(d.pts, d.sigma, d.epts, d.esigma, getattr(d, "bpts", None), getattr(d, "bsig", None),
                   getattr(d, "cpts", None), getattr(d, "csig", None))


@dataclass
class LocalizationConfig:
    # ZED LEFT lens (the left image's origin) in base_link: the rear mount, level, looking backwards.
    # robot.yaml stores the camera centre; vision.zed_left_lens converts.
    cam_x: float = -0.19
    cam_y: float = -0.06
    cam_z: float = 0.35
    cam_pitch_deg: float = 0.0
    cam_yaw_deg: float = 180.0      # 180 = the ZED looks backwards
    cam_fovy_deg: float = 70.0
    cam_width: int = 672
    cam_height_px: int = 376
    use_lines: bool = True
    use_tof: bool = True
    use_base: bool = True
    tilt_nuisance: bool = True
    min_points: int = 25
    maha_gate: float = 25.0
    relocalise_streak: int = 6
    tof_noise: float = 0.005
    tof_x_min: float = 2.1          # ToF fixes only in front of the trees
    zupt_still_s: float = 0.3
    zupt_samples: int = 50
    init_view_range: float = 0.8
    front_tofs: dict = field(default_factory=lambda: dict(FRONT_TOFS))

    def camera(self) -> CameraModel:
        return CameraModel(width=self.cam_width, height=self.cam_height_px, fovy_deg=self.cam_fovy_deg,
                           x=self.cam_x, y=self.cam_y, z=self.cam_z, pitch_deg=self.cam_pitch_deg,
                           yaw_deg=self.cam_yaw_deg)


class LocalizationCore:
    IDLE, INIT, TRACKING = "idle", "init_scan", "tracking"

    def __init__(self, cfg: LocalizationConfig | None = None, field_cfg=SIM_FIELD):
        self.cfg = cfg or LocalizationConfig()
        self.field = field_cfg
        self.cam = self.cfg.camera()
        self.proj = FloorProjector(self.cam)
        self.lm = LineMap(centerline_segments())
        self.lm_edge = LineMap(perimeter_inner_edges())
        self.lm_base = LineMap(base_contact_segments(field_cfg), junction=0.0)
        self.lm_corner = LineMap(base_corner_stubs(field_cfg), junction=0.0)
        self.estimate = None     # operator's pose estimate (WebUI), survives reset()
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        self.state = self.IDLE
        self.ekf: Optional[EKF] = None
        self.t = 0.0
        self.gyro_bias = 0.0
        self.still_time = 0.0
        self.zupt_buf = []
        self.rej_streak = 0
        self.tof_rej = 0
        self.tof_prev = {}
        self.cal_b = np.zeros(3)
        self.cal_P = np.diag([math.radians(0.15) ** 2, math.radians(0.25) ** 2, 0.003 ** 2])
        self.cal_Qf = np.diag([math.radians(0.12) ** 2, math.radians(0.12) ** 2, 0.0005 ** 2])
        self.stats = {"frames": 0, "fixes": 0, "rejected": 0, "tof_fixes": 0, "tof_edge_fixes": 0,
                      "relocalise": 0}
        self.events = []
        self.rel = np.zeros(3)            # pose relative to the placement pose, during init
        self.rel_hist = []                # (t, rel)
        self.init_shots = []              # (pts world-of-placement, sigma, visible grid)
        self.shot_after = None
        self.init_info = {}
        self.init_alt = None
        self.disamb_after = None
        self.disamb_frames = []
        self.last_match = None

    @property
    def initialized(self):
        return self.state == self.TRACKING and self.ekf is not None

    def pose(self):
        if self.ekf is not None:
            return self.ekf.mu
        if self.estimate is not None:            # dead reckoning from the operator's estimate
            return se2_compose(self.estimate["pose"], self.rel)
        return self.rel.copy()

    def cov(self):
        if self.ekf is not None:
            return self.ekf.P
        if self.estimate is not None:
            return np.diag(np.square(self.estimate["sd"]))
        return np.diag([1.0, 1.0, 1.0])

    # ------------------------------------------------------------------ operator estimate
    def set_estimate(self, t: float, pose, sd=(0.08, 0.08, math.radians(8.0))):
        """Where the operator says the robot is (WebUI click on the field, or the start sector).
        While there is no EKF the pose is this estimate plus dead reckoning, and the start-sector
        init only searches around it, so the five look-alike sectors cannot be confused. Set
        while tracking, it re-initialises the filter at that pose with this uncertainty."""
        pose = np.asarray(pose, float).copy()
        pose[2] = wrap(pose[2])
        sd = np.asarray(sd, float)
        if self.state == self.TRACKING:
            self.init_from_pose(t, pose, sd)
            return
        self.estimate = {"pose": pose, "sd": sd}
        self.rel = np.zeros(3)
        self.rel_hist = [(t, self.rel.copy())] if self.state == self.INIT else []
        if self.state == self.INIT:              # shots so far were taken relative to the old origin
            self.init_shots = []
        self._event(f"estimate {np.round(pose, 3).tolist()}")

    def clear_estimate(self):
        self.estimate = None

    def gains(self):
        return self.ekf.gains if self.ekf is not None else np.ones(2)

    def tilt_cal(self):
        """Learned camera (roll, pitch, height) bias: deg, deg, mm."""
        return [math.degrees(self.cal_b[0]), math.degrees(self.cal_b[1]), 1000 * self.cal_b[2]]

    def _event(self, msg):
        self.events.append((round(self.t, 3), msg))

    # ------------------------------------------------------------------ prediction
    def predict(self, t: float, dxb: float, dyb: float, gyro_z: float, dt: float, stopped: bool):
        """dxb, dyb: body-frame displacement from the encoders over dt; gyro_z: mean yaw rate
        (rad/s, uncorrected) over dt; stopped: no motion commanded and encoders still."""
        self.t = t
        self.still_time = self.still_time + dt if stopped else 0.0
        if self.still_time > self.cfg.zupt_still_s:     # ZUPT: robot still, gyro reads pure bias
            self.zupt_buf.append(gyro_z)
            if len(self.zupt_buf) >= self.cfg.zupt_samples:
                b = float(np.mean(self.zupt_buf))
                self.gyro_bias = b if self.gyro_bias == 0.0 else 0.7 * self.gyro_bias + 0.3 * b
                self.zupt_buf = []
        else:
            self.zupt_buf = []
        dth = (gyro_z - self.gyro_bias) * dt
        if self.state == self.INIT or self.ekf is None:
            self.rel = se2_compose(self.rel, np.array([dxb, dyb, dth]))
            self.rel_hist.append((t, self.rel.copy()))
            if len(self.rel_hist) > 400:
                self.rel_hist = self.rel_hist[-400:]
        if self.ekf is not None:
            self.ekf.predict(t, dxb, dyb, dth, dt)

    def _rel_at(self, tc):
        if not self.rel_hist:
            return self.rel.copy()
        return min(self.rel_hist, key=lambda h: abs(h[0] - tc))[1].copy()

    # ------------------------------------------------------------------ init
    def begin_init(self, t: float):
        """Start the global start-sector initialisation (elevator raise, robot in place)."""
        if self.estimate is not None:            # the robot may have moved since the estimate was set
            self.estimate["pose"] = self.pose().copy()
        self.reset()
        self.state = self.INIT
        self.t = t
        self._event("init: scan started")

    def request_shot(self, t: float):
        """Take the next frame captured at or after t as an init shot."""
        self.shot_after = t

    @property
    def n_shots(self):
        return len(self.init_shots)

    def _view_grid(self):
        vv, uu = np.mgrid[12:self.cam.height - 12:3, 12:self.cam.width - 12:3]
        fp, ok, rg = self.proj.project(uu.ravel().astype(float), vv.ravel().astype(float), 0.0, 0.0)
        # Only near floor: the start sector's own dividers (a box in a neighbouring sector can hide
        # anything farther, so missing far tape is not evidence).
        return fp[ok & (rg < self.cfg.init_view_range)]

    def finish_init(self, t: float, true_sector=None):
        if not self.init_shots:
            raise RuntimeError("finish_init without any init shots")
        P = np.vstack([s[0] for s in self.init_shots])
        S = np.concatenate([s[1] for s in self.init_shots])
        vis = np.vstack([s[2] for s in self.init_shots])
        sets = [(self.lm, P, S)]
        # Perimeter tape is left out of the coverage model: next to a dark venue floor it merges
        # into one long dark run and is not detected, so not seeing it is not evidence.
        cover = Coverage(centerline_segments()[4:], vis)
        if self.estimate is not None:
            # Operator estimate: search only around it (wider in yaw, a click is rough).
            e = self.estimate["pose"]
            k, m, margin, scored = init_from_hypotheses(
                sets, [(e[0], e[1])], yaw0=e[2], coverage=cover,
                grid=((-0.08, 0.0, 0.08), (-0.08, 0.0, 0.08), np.radians([-10, -5, 0, 5, 10])))
            k = self._sector_of(m.pose)
        else:
            hyps = [processing_center(k) for k in range(5)]
            k, m, margin, scored = init_from_hypotheses(sets, hyps, yaw0=0.0, coverage=cover)
        self.init_scores = [(kk, round(sc, 1), round(getattr(mm, "coverage", -1), 3), round(mm.frac_all, 3))
                            for sc, kk, mm in scored]
        pose_now = se2_compose(m.pose, self.rel)          # the fit is for the placement pose
        self.init_info = {"est_sector": int(k), "margin": float(min(margin, 1e6)), "n_in": int(m.n_in),
                          "rms_in": float(m.rms_in), "shots": len(self.init_shots),
                          "from_estimate": self.estimate is not None}
        if true_sector is not None:
            self.init_info["true_sector"] = int(true_sector)
        cov = m.cov + np.diag([0.01 ** 2, 0.01 ** 2, math.radians(0.5) ** 2])
        self.ekf = EKF(pose_now, cov)
        self.ekf.predict(t, 0.0, 0.0, 0.0, 0.01)
        self.init_alt = None
        if len(scored) > 1 and margin < AMBIG_MARGIN:
            alt = scored[1][2]
            self.init_alt = {"sector": int(scored[1][1]), "offset": (alt.pose - m.pose)[:2].tolist()}
        self.state = self.TRACKING
        self.t = t
        self.estimate = None
        self._event(f"init sector {k} margin {margin:.0f}" + (" (ambiguous)" if self.init_alt else ""))
        return self.init_info

    @staticmethod
    def _sector_of(pose):
        return int(np.argmin([abs(processing_center(k)[1] - pose[1]) for k in range(5)]))

    def init_from_pose(self, t, pose, sd=(0.02, 0.02, math.radians(1.0))):
        """Manual init (WebUI / known placement)."""
        self.reset()
        self.estimate = None
        self.ekf = EKF(np.asarray(pose, float), np.diag(np.square(sd)))
        self.ekf.predict(t, 0.0, 0.0, 0.0, 0.01)
        self.state = self.TRACKING
        self.t = t
        self._event(f"init from pose {np.round(pose, 3).tolist()}")

    @property
    def needs_disambiguation(self):
        return self.init_alt is not None

    def request_disambiguation(self, t: float):
        """Robot is out of the start sector, still, facing the cultivation zone: the next three
        frames captured after t decide between the estimate and the runner-up sector."""
        if self.init_alt is None:
            return
        self.disamb_after = t
        self.disamb_frames = []

    def _disambiguate(self):
        alt = self.init_alt
        self.init_alt = None
        self.disamb_after = None
        sets = [(self.lm, np.vstack([d.pts for d in self.disamb_frames]),
                 np.concatenate([d.sigma for d in self.disamb_frames]))]
        P0 = np.diag([0.02 ** 2, 0.02 ** 2, math.radians(1.0) ** 2])
        a = self.ekf.mu
        b = a.copy()
        b[:2] += alt["offset"]
        ma = match_lines(sets, a, P0, iters=12)
        mb = match_lines(sets, b, P0, iters=12)
        # 100-round check: correct keeps won by >= 0.05, wrong ones lost by >= 0.04 -> plain comparison
        switch = mb.frac_all > ma.frac_all and mb.n_in > ma.n_in
        self._event(f"disambiguate: keep {ma.frac_all:.2f}/{ma.n_in} vs alt sector {alt['sector']} "
                    f"{mb.frac_all:.2f}/{mb.n_in} -> {'SWITCH' if switch else 'keep'}")
        self.init_info["disambiguated"] = {"alt_sector": alt["sector"], "switch": bool(switch),
                                           "keep": [ma.frac_all, ma.n_in], "alt": [mb.frac_all, mb.n_in]}
        if switch:
            self.ekf.x[:3] = mb.pose
            self.ekf.inflate_pose(np.diag([0.01 ** 2, 0.01 ** 2, math.radians(0.5) ** 2]))
            self.init_info["est_sector"] = alt["sector"]
        self.disamb_frames = []

    # ------------------------------------------------------------------ camera
    def _sets(self, d: Detection):
        s = [(self.lm, d.pts, d.sigma), (self.lm_edge, d.epts, d.esigma)]
        if self.cfg.use_base and len(d.bpts):
            s += [(self.lm_base, d.bpts, d.bsig), (self.lm_corner, d.cpts, d.csig)]
        return s

    def on_detection(self, tc: float, d: Detection):
        """A processed frame captured at tc (it may arrive late: the fix is applied at tc and
        the odometry + ToF updates since are replayed)."""
        self.stats["frames"] += 1
        if self.state == self.INIT:
            if self.shot_after is not None and tc + 1e-9 >= self.shot_after:
                rel = self._rel_at(tc)
                c, s = math.cos(rel[2]), math.sin(rel[2])
                Rm = np.array([[c, -s], [s, c]])
                self.init_shots.append((d.pts @ Rm.T + rel[:2], d.sigma, self._view_grid() @ Rm.T + rel[:2]))
                self.shot_after = None
            return None
        if self.ekf is None:
            return None
        if self.disamb_after is not None and tc + 1e-9 >= self.disamb_after:
            self.disamb_frames.append(d)
            if len(self.disamb_frames) >= 3:
                self._disambiguate()
            return None
        if not self.cfg.use_lines or d.n_points < self.cfg.min_points:
            return None
        return self._apply_match(tc, d)

    def _apply_match(self, tc, d):
        _, mu_tc, P_tc = self.ekf.state_at(tc)
        nuis = (dict(cam=(self.cam.x, self.cam.y, self.cam.z), mean=self.cal_b, cov=self.cal_P + self.cal_Qf)
                if self.cfg.tilt_nuisance else None)
        m = match_lines(self._sets(d), mu_tc, P_tc, nuis=nuis)
        jump = m.pose - mu_tc
        jump[2] = wrap(jump[2])
        maha = float(jump @ np.linalg.solve(P_tc, jump))
        acc = m.ok and maha < self.cfg.maha_gate
        if acc:
            self.ekf.apply_delayed(tc, m.pose, m.cov)
            if m.nuis is not None:
                # frame tilt = bias + white noise; condition the bias on the frame's posterior
                S = self.cal_P + self.cal_Qf
                K = self.cal_P @ np.linalg.inv(S)
                self.cal_b = self.cal_b + K @ (m.nuis - self.cal_b)
                self.cal_P = self.cal_P - K @ (S - m.nuis_cov) @ K.T
                self.cal_P = 0.5 * (self.cal_P + self.cal_P.T) + np.diag([1e-12, 1e-12, 1e-12])
            self.stats["fixes"] += 1
            self.rej_streak = 0
        else:
            self.stats["rejected"] += 1
            # Good-looking fits that keep disagreeing with the filter mean the filter is the
            # one that is wrong (overconfident after a blind stretch): loosen and re-acquire.
            self.rej_streak = self.rej_streak + 1 if (m.ok and m.n_in >= 60) else 0
            if self.rej_streak >= self.cfg.relocalise_streak:
                self.ekf.inflate_pose(np.diag([0.03 ** 2, 0.03 ** 2, math.radians(1.5) ** 2]))
                self._event("relocalise: filter overconfident, pose cov inflated")
                self.stats["relocalise"] += 1
                self.rej_streak = 0
        self.last_match = {"t": tc, "ok": bool(m.ok), "accepted": bool(acc), "n_in": int(m.n_in),
                           "rms_mm": 1000 * float(m.rms_in), "maha": maha}
        return m, mu_tc, maha, acc

    # ------------------------------------------------------------------ ToF
    def on_tof(self, t: float, ranges: dict):
        """ranges: {"front_left": metres or None, "front_right": ...}. Call at the ToF rate."""
        if not self.cfg.use_tof or self.ekf is None or self.state != self.TRACKING:
            return
        mu = self.ekf.mu
        if mu[0] < self.cfg.tof_x_min:
            self.tof_prev = {}
            return
        X = tree_front_x(self.field)
        c, s = math.cos(mu[2]), math.sin(mu[2])
        half = TREE_BASE["width"] / 2
        xs, used = [], {}
        for name in ("front_left", "front_right"):
            sx_, oy = self.cfg.front_tofs[name]
            off = s * sx_ + c * oy
            ray_y = mu[1] + off
            d = ranges.get(name)
            near = [k for k in range(3) if abs(ray_y - tree_center_y(k, self.field)) < half + 0.05]
            on = d is not None and d <= 0.30 and bool(near)
            prev = self.tof_prev.get(name)
            self.tof_prev[name] = (on, ray_y)
            if prev is not None and prev[0] != on and near:
                # The ray just crossed a side edge of a tree base: the edge's y is known, so
                # this is a y fix - the only one in front of a tree.
                mid = 0.5 * (prev[1] + ray_y)
                edges = [tree_center_y(k, self.field) + q * half for k in near for q in (-1, 1)]
                e = min(edges, key=lambda v: abs(v - mid))
                step = abs(ray_y - prev[1])
                if abs(e - mid) < 0.04 and step < 0.03:
                    z = np.array([e + (ray_y - prev[1]) / 2 - off])
                    Rm = np.diag([step ** 2 / 12 + 0.003 ** 2])
                    if self.ekf.update_xy_yaw(z, Rm, [1]):
                        self.stats["tof_edge_fixes"] += 1
                        mu = self.ekf.mu
            if not any(abs(ray_y - tree_center_y(k, self.field)) < half - 0.035 for k in range(3)):
                continue
            if d is None or d > 0.45:
                continue
            xs.append(X - (sx_ + d) * c + oy * s)
            used[name] = d
        if not xs:
            return
        sd = self.cfg.tof_noise
        if len(used) == 2:
            span = self.cfg.front_tofs["front_left"][1] - self.cfg.front_tofs["front_right"][1]
            th = math.atan2(used["front_left"] - used["front_right"], span)
            z, Rm, mask = (np.array([float(np.mean(xs)), th]),
                           np.diag([(sd / 1.4 + 0.002) ** 2, (1.5 * sd / span) ** 2]), [0, 2])
        else:
            z, Rm, mask = np.array([xs[0]]), np.diag([(sd + 0.002) ** 2 + (0.1 * 0.004) ** 2]), [0]
        if self.ekf.update_xy_yaw(z, Rm, mask):
            self.stats["tof_fixes"] += 1
            self.tof_rej = 0
        else:
            self.tof_rej += 1
            if self.tof_rej >= 25:        # consistent ToF disagreeing: the filter's x is the wrong one
                self.ekf.inflate_pose(np.diag([0.03 ** 2, 0.0, 0.0]))
                self._event("ToF: x covariance inflated")
                self.tof_rej = 0

    # ------------------------------------------------------------------ status
    def status(self) -> dict:
        sd = np.sqrt(np.diag(self.cov()))
        return {"state": self.state, "initialized": self.initialized, "t": self.t,
                "pose": self.pose().tolist(), "sd": sd.tolist(), "gains": self.gains().tolist(),
                "gyro_bias_dps": math.degrees(self.gyro_bias), "tilt_cal": self.tilt_cal(),
                "shots": self.n_shots, "ambiguous": self.needs_disambiguation,
                "estimate": None if self.estimate is None else {
                    "pose": self.estimate["pose"].tolist(), "sd": self.estimate["sd"].tolist()},
                "init": self.init_info, "stats": dict(self.stats), "last_match": self.last_match}


# ---------------------------------------------------------------------- IMU helpers
def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def quat_to_R(q):
    """(x, y, z, w) ROS order -> rotation matrix."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """rotation matrix -> (x, y, z, w)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 0.5 / math.sqrt(tr + 1.0)
        return np.array([(R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s])
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = np.zeros(4)
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return q


def euler_zyx_to_R(yaw, pitch, roll):
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    cr, sr = math.cos(roll), math.sin(roll)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ _ry(pitch) @ Rx


def R_to_euler_zyx(R):
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return yaw, pitch, roll


def imu_mount_R(mount_pitch_deg: float, mount_yaw_deg: float = 0.0):
    """base_link <- zed imu_link: the ZED 2 is mounted level in roll, pitched down, and turned by
    mount_yaw_deg about the vertical (180 = looking backwards)."""
    a = math.radians(mount_yaw_deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ _ry(math.radians(mount_pitch_deg))


def chassis_tilt_from_imu(q_world_imu, mount_pitch_deg: float, mount_yaw_deg: float = 0.0):
    """ZED IMU fused orientation (x, y, z, w) -> chassis (pitch, roll) in rad, the convention of
    vision.rot_pitch_roll (pitch > 0 = nose down)."""
    R_wb = quat_to_R(q_world_imu) @ imu_mount_R(mount_pitch_deg, mount_yaw_deg).T
    _, pitch, roll = R_to_euler_zyx(R_wb)
    return pitch, roll


def yaw_rate_from_imu(gyro_imu, mount_pitch_deg: float, mount_yaw_deg: float = 0.0):
    """ZED IMU angular velocity (imu frame) -> base_link yaw rate."""
    return float((imu_mount_R(mount_pitch_deg, mount_yaw_deg) @ np.asarray(gyro_imu, float))[2])
