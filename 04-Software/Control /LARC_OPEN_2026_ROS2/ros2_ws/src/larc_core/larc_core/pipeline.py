"""Headless end-to-end round: SimWorld -> FieldPerception -> LocalizationCore -> MissionCore.

This is the ROS graph without ROS: the same classes, the same rates, the same 70 ms camera
latency. It is what the smoke test, the Docker e2e test and the WebUI mock backend run.

  python -m larc_core.pipeline --seed 3                    # one round, full robot, AI detector
  python -m larc_core.pipeline --seed 3 --detector classical --video out/seed3.mp4
  python -m larc_core.pipeline --seed 3 --max-time 60      # quick smoke (init + first lane)
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np

from . import bean_color
from .field_geometry import FIELD_X, FIELD_Y
from .localization import LocalizationConfig, LocalizationCore
from .localizer import se2_compose, wrap
from .mission import MissionConfig, MissionCore, Observation, RoundInfo
from .perception import FieldPerception
from .sim_world import SimConfig, SimWorld
from .sorting import SortingTable


@dataclass
class PipelineConfig:
    sim: SimConfig = field(default_factory=SimConfig)
    mission: MissionConfig = field(default_factory=MissionConfig)
    sorting: SortingTable = field(default_factory=SortingTable)
    detector: str = "ai"              # "ai" | "classical"
    backend: str = "auto"
    weights: str | None = None
    cam_hz: float = 15.0
    tof_hz: float = 50.0
    sep_hz: float = 30.0
    cand_hz: float = 10.0
    latency_s: float = 0.07
    imu_level: bool = True
    log_dt: float = 0.1
    zed_pose_hz: float = 30.0         # ZED SDK positional tracking (zed_wrapper ~/pose)


class Pipeline:
    def __init__(self, cfg: PipelineConfig | None = None, video: str | None = None, on_tick=None):
        self.cfg = cfg = cfg or PipelineConfig()
        self.world = SimWorld(cfg.sim)
        cam = self.world.cam
        self.loc = LocalizationCore(LocalizationConfig(cam_x=cam.x, cam_y=cam.y, cam_z=cam.z,
                                                       cam_pitch_deg=cam.pitch_deg, cam_yaw_deg=cam.yaw_deg,
                                                       cam_fovy_deg=cam.fovy_deg,
                                                       cam_width=cam.width, cam_height_px=cam.height,
                                                       tof_noise=cfg.sim.em.tof_noise))
        self.perc = FieldPerception(cam, detector=cfg.detector, backend=cfg.backend, weights=cfg.weights,
                                    seed=cfg.sim.seed)
        self.mission = MissionCore(cfg.mission, cfg.sorting)
        self.mission.cfg.max_time = cfg.sim.max_time
        self.on_tick = on_tick
        self.t = 0.0
        self.pending = []
        self.next_cam = self.next_tof = self.next_sep = self.next_cand = self.next_log = 0.0
        self.log = []
        self.obs = Observation(0.0)
        self.odom = np.zeros(3)           # chassis dead reckoning: encoders + bias-corrected gyro
        self.zed_pose, self.zed_t, self.next_zed = None, None, 0.0
        self.sep_seen = []
        self.candidates = []
        self.last_frame = None
        self.last_info = None
        self.cmd = None
        self.timing = {"perception_ms": [], "tick_ms": []}
        self.video = None
        if video:
            Path(video).parent.mkdir(parents=True, exist_ok=True)
            self.video = cv2.VideoWriter(video, cv2.VideoWriter_fourcc(*"mp4v"), cfg.cam_hz, (576 * 2, 480))

    # ------------------------------------------------------------------ loop
    def _camera(self):
        w, loc = self.world, self.loc
        need = loc.state == loc.TRACKING or loc.shot_after is not None or self.video is not None
        if not need:
            return
        img = w.render_zed()
        pitch, roll = w.imu_tilt() if self.cfg.imu_level else (0.0, 0.0)
        d, raw, info = self.perc.process(img, pitch, roll)
        self.timing["perception_ms"].append(info["total_ms"])
        self.last_frame, self.last_info = (img, raw), info
        self.pending.append((self.t + self.cfg.latency_s, self.t, d))

    def tick(self):
        cfg, w, loc = self.cfg, self.world, self.loc
        dt = cfg.sim.dt
        t0 = time.perf_counter()
        # 1. mission decides from the latest observation
        cmd = self.mission.step(self.obs)
        self.cmd = cmd
        for r in cmd.loc_requests:
            if r == "begin_init":
                loc.begin_init(self.t)
            elif r == "shot":
                loc.request_shot(self.t)
            elif r == "finish_init":
                loc.finish_init(self.t, true_sector=w.rnd.start_sector)
            elif r == "disambiguate":
                loc.request_disambiguation(self.t)
        # 2. the Teensy executes it (safe stop while the link is down)
        w.command(cmd.vx, cmd.vy, cmd.wz, elevator=cmd.elevator, intake_lower=cmd.intake_lower,
                  intake_upper=cmd.intake_upper, separator=cmd.separator, doors=cmd.doors)
        # 3. physics
        w.step(dt)
        self.t = w.t
        # 4. sensors -> estimator
        dxb, dyb = w.odometry(dt)
        g = w.gyro_z()
        stopped = abs(cmd.vx) + abs(cmd.vy) + abs(cmd.wz) < 1e-9 and w.wheels_still()
        loc.predict(self.t, dxb, dyb, g, dt, stopped)
        self.odom = se2_compose(self.odom, np.array([dxb, dyb, (g - loc.gyro_bias) * dt]))
        if self.t + 1e-9 >= self.next_zed:
            self.next_zed += 1.0 / cfg.zed_pose_hz
            self.zed_pose, self.zed_t = w.zed_sdk_pose(), self.t
        if self.t + 1e-9 >= self.next_cam:
            self.next_cam += 1.0 / cfg.cam_hz
            self._camera()
            if self.video is not None:
                self._video_frame()
        ready = [p for p in self.pending if p[0] <= self.t + 1e-9]
        self.pending = [p for p in self.pending if p[0] > self.t + 1e-9]
        for _, tc, d in ready:
            loc.on_detection(tc, d)
        if self.t + 1e-9 >= self.next_tof:
            self.next_tof = max(self.next_tof + 1.0 / cfg.tof_hz, self.t)
            loc.on_tof(self.t, w.tof())
        sep = []
        if self.t + 1e-9 >= self.next_sep:
            self.next_sep += 1.0 / cfg.sep_hz
            col, _ = bean_color.classify(w.render_separator())
            sep.append(col)
            self.sep_seen.append(col)
        if self.t + 1e-9 >= self.next_cand:
            self.next_cand += 1.0 / cfg.cand_hz
            self.candidates = w.bean_candidates()
        faults = set()
        if not w.link_ok():
            faults.add("link")
        self.obs = Observation(t=self.t, pose=loc.pose().copy(), pose_sd=np.sqrt(np.diag(loc.cov())),
                               yaw_rate=g - loc.gyro_bias, loc_state=loc.state, loc_shots=loc.n_shots,
                               loc_ambiguous=loc.needs_disambiguation, elevator=w.elevator_state(),
                               separator_colors=sep, bean_candidates=self.candidates, faults=faults,
                               odom=self.odom.copy(), zed_pose=self.zed_pose, zed_t=self.zed_t)
        if loc.initialized and self.t + 1e-9 >= self.next_log:
            self.next_log += cfg.log_dt
            self.log.append((self.t, *w.truth.pose, *loc.pose(), *np.sqrt(np.diag(loc.cov()))))
        self.timing["tick_ms"].append(1000 * (time.perf_counter() - t0))
        if self.on_tick is not None:
            self.on_tick(self)

    def run(self, max_time: float | None = None):
        max_time = max_time or self.cfg.sim.max_time
        t_wall = time.time()
        self.mission.start(RoundInfo.from_dict(self.world.round_info()), self.t)
        while self.t < max_time and not self.mission.done:
            self.tick()
        self.wall_time = time.time() - t_wall
        if self.video is not None:
            self.video.release()
        return self.result()

    def close(self):
        self.world.close()

    # ------------------------------------------------------------------ output
    def result(self) -> dict:
        w, m, loc = self.world, self.mission, self.loc
        L = np.array(self.log) if self.log else np.zeros((0, 10))
        err = L[:, 4:7] - L[:, 1:4]
        if len(err):
            err[:, 2] = (err[:, 2] + np.pi) % (2 * np.pi) - np.pi
        exy = np.hypot(err[:, 0], err[:, 1]) if len(err) else np.zeros(1)
        sim_picks = w.picks
        ok = [p for p in sim_picks if p["outcome"] == "ok"]
        # mission's intended slot vs what the intake physically took
        matched = 0
        for mp in m.picks:
            if mp.get("veto"):
                continue
            hit = [p for p in ok if p.get("slot") == mp["slot"]]
            matched += bool(hit)
        sc = w.score()
        pm = np.array(self.timing["perception_ms"]) if self.timing["perception_ms"] else np.zeros(1)
        return {
            "seed": w.rnd.seed, "start_sector": w.rnd.start_sector, "pools": w.rnd.pools,
            "boxes": w.rnd.box_sectors, "robot": self.cfg.sim.robot, "cam_pitch_deg": self.cfg.sim.cam_pitch_deg,
            "detector": self.perc.detector, "backend": self.perc.backend, "load_errors": self.perc.load_errors,
            "init": loc.init_info, "init_ok": loc.init_info.get("est_sector") == w.rnd.start_sector,
            "sim_time": round(self.t, 2), "wall_time": round(getattr(self, "wall_time", 0.0), 1),
            "mission_state": m.state, "abort_reason": m.abort_reason,
            "picks_attempted": len([p for p in m.picks if not p.get("veto")]),
            "picks_vetoed": len([p for p in m.picks if p.get("veto")]),
            "picks_ok": len(ok), "picks_on_target": matched,
            "picks_miss": len([p for p in sim_picks if p["outcome"] != "ok"]),
            "deposits": w.deposits, "violations": w.violations, "score": sc,
            "mission_score_estimate": m.score_estimate(),
            "track_rms_mm": float(np.sqrt(np.mean(exy ** 2)) * 1000),
            "track_max_mm": float(exy.max() * 1000),
            "track_yaw_rms_deg": float(np.degrees(np.sqrt(np.mean(err[:, 2] ** 2)))) if len(err) else None,
            "loc_stats": loc.stats, "tilt_cal": loc.tilt_cal(), "gains": loc.gains().tolist(),
            "perception_ms_mean": float(pm.mean()), "tick_ms_mean": float(np.mean(self.timing["tick_ms"] or [0])),
            "mission_events": m.events, "loc_events": loc.events, "sim_events": w.events,
        }

    def _video_frame(self):
        w = self.world
        ov = cv2.cvtColor(w.render("overview", 576, 480), cv2.COLOR_RGB2BGR)
        f = 240 / math.tan(math.radians(16.5))

        def to_px(x, y):
            return int(288 + f * (-(y - FIELD_Y / 2)) / 6.2), int(240 - f * (x - FIELD_X / 2) / 6.2)
        if self.loc.ekf is not None:
            mu = self.loc.pose()
            u, v = to_px(mu[0], mu[1])
            u2, v2 = to_px(mu[0] + 0.25 * math.cos(mu[2]), mu[1] + 0.25 * math.sin(mu[2]))
            cv2.circle(ov, (u, v), 6, (0, 140, 255), 2)
            cv2.line(ov, (u, v), (u2, v2), (0, 140, 255), 2)
            e = (mu - w.truth.pose)[:2] * 1000
            cv2.putText(ov, f"t={self.t:5.1f}s err {e[0]:+5.1f},{e[1]:+5.1f} mm  {self.mission.state}", (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
        if self.last_frame is not None:
            img, raw = self.last_frame
            zed = self.perc.overlay(img, raw, self.last_info)
        else:
            zed = np.zeros((376, 672, 3), np.uint8)
        zed = cv2.resize(zed, (576, int(576 * zed.shape[0] / zed.shape[1])))
        canvas = np.full((480, 576, 3), 30, np.uint8)
        canvas[:zed.shape[0]] = zed
        sc = w.score()
        cv2.putText(canvas, f"score {sc['points']}  picks ok {sum(p['outcome'] == 'ok' for p in w.picks)}"
                            f"  fixes {self.loc.stats['fixes']}", (8, zed.shape[0] + 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1, cv2.LINE_AA)
        cv2.putText(canvas, self.mission.detail[:60], (8, zed.shape[0] + 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (180, 220, 255), 1, cv2.LINE_AA)
        self.video.write(np.hstack([ov, canvas]))


def summary_line(r: dict) -> str:
    return (f"seed {r['seed']:3d} init_ok {r['init_ok']}  track rms {r['track_rms_mm']:5.1f} max "
            f"{r['track_max_mm']:5.1f} mm  picks ok {r['picks_ok']}/{r['picks_attempted']} "
            f"on-target {r['picks_on_target']}  score {r['score']['points']} (robot thinks "
            f"{r['mission_score_estimate']})  viol {sum(r['violations'].values())}  state {r['mission_state']}"
            f"  t={r['sim_time']}s wall={r['wall_time']}s [{r['backend']}]")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--seed", type=int, default=3)
    p.add_argument("--detector", default="ai", choices=["ai", "classical"])
    p.add_argument("--backend", default="auto")
    p.add_argument("--robot", default="full", choices=["full", "box"])
    p.add_argument("--cam-pitch", type=float, default=45.0)
    p.add_argument("--max-time", type=float, default=480.0)
    p.add_argument("--link-drop", type=float, nargs=2, default=None, metavar=("T0", "T1"))
    p.add_argument("--video")
    p.add_argument("--json")
    a = p.parse_args(argv)
    sim = SimConfig(seed=a.seed, robot=a.robot, cam_pitch_deg=a.cam_pitch, max_time=a.max_time,
                    link_drop=tuple(a.link_drop) if a.link_drop else None)
    pl = Pipeline(PipelineConfig(sim=sim, detector=a.detector, backend=a.backend), video=a.video)
    try:
        r = pl.run(a.max_time)
    finally:
        pl.close()
    print(summary_line(r))
    if a.json:
        Path(a.json).parent.mkdir(parents=True, exist_ok=True)
        Path(a.json).write_text(json.dumps(r, indent=1, default=float))
    return r


if __name__ == "__main__":
    main()
