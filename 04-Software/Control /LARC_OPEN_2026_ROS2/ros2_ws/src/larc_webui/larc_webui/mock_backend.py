"""ROS-free backend: the larc_core Pipeline (MuJoCo world + perception + EKF + mission, the same
classes the nodes wrap) plus the Teensy firmware emulator answering the component tests.

Everything that touches MuJoCo runs on ONE thread (the GL context is thread-bound); HTTP handlers
hand work to it through a queue (_call).
"""
from __future__ import annotations

import math
import queue
import threading
import time

import cv2
import numpy as np

from larc_core import protocol as P
from larc_core.mission import Command, RoundInfo
from larc_core.pipeline import Pipeline, PipelineConfig
from larc_core.sim_world import SimConfig
from larc_core.sorting import SortingTable
from larc_core.teensy_emulator import TeensyEmulator
from larc_core.teleop import ManualDrive

from .backend_base import Backend, RateMeter

ACK_NAMES = {P.ACK_OK: "ok", P.ACK_BAD_ARGS: "bad args", P.ACK_BUSY: "busy", P.ACK_ESTOP: "e-stop engaged",
             P.ACK_UNKNOWN: "unknown command"}


class MockBackend(Backend):
    mode = "mock"

    def __init__(self, seed=3, robot="full", detector="ai", backend="auto", rtf=1.0, overlay_hz=8.0,
                 cam_pitch_deg=None, cam_yaw_deg=None, sorting: SortingTable | None = None, state_hz=10.0):
        super().__init__()
        # ZED mount: None = the robot model's (rear, level, yaw 180)
        self.opts = dict(seed=seed, robot=robot, detector=detector, backend=backend, cam_pitch_deg=cam_pitch_deg,
                         cam_yaw_deg=cam_yaw_deg)
        self.rtf, self.overlay_hz, self.state_hz = rtf, overlay_hz, state_hz
        self.sorting = sorting or SortingTable()
        self.q = queue.Queue()
        self.alive = False
        self.ready = threading.Event()
        self.error = None
        self.jog = (0.0, 0.0, 0.0)
        self.manual_mode = False
        self.manual = ManualDrive()
        self.estopped = False
        self.emu = TeensyEmulator()
        self.emu_lock = threading.Lock()
        self.emu_parser = P.FrameParser()
        self.emu_seq = P.Sequencer()
        self.emu_acks = {}
        self.cam_rate = RateMeter()
        self.pl = None
        self.th = None

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self.alive = True
        self.th = threading.Thread(target=self._run, daemon=True, name="mock-sim")
        self.th.start()
        return self

    def shutdown(self):
        self.alive = False
        if self.th is not None:
            self.th.join(timeout=5.0)

    def _make(self):
        if self.pl is not None:
            self.pl.close()
        o = self.opts
        mount = {k: o[k] for k in ("cam_pitch_deg", "cam_yaw_deg") if o.get(k) is not None}
        sim = SimConfig(seed=o["seed"], robot=o["robot"], max_time=1e9, **mount)
        pl = Pipeline(PipelineConfig(sim=sim, sorting=self.sorting, detector=o["detector"], backend=o["backend"]))
        step = pl.mission.step

        def step_with_jog(obs, _step=step, _pl=pl):
            cmd = _step(obs)
            if self.estopped:
                self.manual.reset()
                return Command(state=cmd.state, detail=cmd.detail, loc_requests=cmd.loc_requests)
            if self.manual_mode:                   # teleop with heading lock (mission paused)
                cmd.vx, cmd.vy, cmd.wz = self.manual.command(obs, time.monotonic())
            elif _pl.mission._gen is None:         # idle / stopped / done: the WebUI jog drives
                cmd.vx, cmd.vy, cmd.wz = self.jog
            return cmd
        pl.mission.step = step_with_jog
        pl.mission.paused = self.manual_mode
        pl.world.estop = self.estopped
        self.pl = pl
        self.clear_trails()
        self.update("round", pl.world.round_info())
        self.update("picks", [])
        self.update("plan", [])
        self.update("vision.backend", pl.perc.backend)

    def _run(self):
        try:
            self._make()
        except Exception as e:  # noqa: BLE001
            self.error = f"{type(e).__name__}: {e}"
            self.ready.set()
            return
        self.ready.set()
        t_wall0, t_sim0 = time.monotonic(), self.pl.t
        next_state = next_ov = next_hb = 0.0
        last_frame = None
        try:
            self._loop(t_wall0, t_sim0, next_state, next_ov, next_hb, last_frame)
        except Exception as e:  # noqa: BLE001 - surface it on /api/health instead of dying silently
            import traceback
            traceback.print_exc()
            self.error = f"simulation thread crashed: {type(e).__name__}: {e}"
            self.update("link.up", False)
        if self.pl is not None:
            self.pl.close()

    def _loop(self, t_wall0, t_sim0, next_state, next_ov, next_hb, last_frame):
        while self.alive:
            self._drain()
            pl = self.pl
            pl.tick()
            with self.emu_lock:
                if pl.t >= next_hb:
                    next_hb = pl.t + 0.1
                    self._emu_send(P.HEARTBEAT, P.heartbeat(0, int(pl.t * 1000) & 0xFFFFFFFF))
                    self._emu_send(P.CMD_DRIVE, P.drive(*self._emu_drive()))
                self.emu.tick(pl.cfg.sim.dt)
                self._emu_poll()
            if pl.last_frame is not None and pl.last_frame is not last_frame:
                last_frame = pl.last_frame
                self.cam_rate.tick()
            now = time.monotonic()
            if now >= next_state:
                next_state = now + 1.0 / self.state_hz
                self._publish_state()
            if now >= next_ov:
                next_ov = now + 1.0 / self.overlay_hz
                self._publish_overlay()
            if self.rtf > 0:
                ahead = (pl.t - t_sim0) / self.rtf - (time.monotonic() - t_wall0)
                if ahead > 0:
                    time.sleep(min(ahead, 0.05))
                elif ahead < -0.5:                 # can't keep up: don't try to catch up later
                    t_wall0, t_sim0 = time.monotonic(), pl.t

    def _drain(self):
        while True:
            try:
                fn, ev, out = self.q.get_nowait()
            except queue.Empty:
                return
            try:
                out["value"] = fn()
            except Exception as e:  # noqa: BLE001
                out["error"] = f"{type(e).__name__}: {e}"
            ev.set()

    def _call(self, fn, timeout=30.0):
        if not self.ready.wait(timeout):
            raise RuntimeError("simulation not ready")
        if self.error:
            raise RuntimeError(self.error)
        ev, out = threading.Event(), {}
        self.q.put((fn, ev, out))
        if not ev.wait(timeout):
            raise TimeoutError("simulation thread did not answer")
        if "error" in out:
            raise RuntimeError(out["error"])
        return out.get("value")

    # ------------------------------------------------------------------ emulator link
    def _emu_drive(self):
        if self.estopped:
            return 0.0, 0.0, 0.0
        c = self.pl.cmd if self.pl is not None and self.pl.cmd is not None else None
        return (c.vx, c.vy, c.wz) if c is not None else self.jog

    def _emu_send(self, mtype, payload) -> int:
        seq = self.emu_seq.next()
        self.emu.write(P.v3_frame(seq, mtype, payload))
        return seq

    def _emu_poll(self):
        for f in self.emu_parser.feed(self.emu.read()):
            d = P.decode(f)
            if isinstance(d, P.TelemFast):
                self.merge("wheels", {"rpm": [round(r, 1) for r in d.rpm], "ticks": list(d.ticks)})
                self.update("sensors.bno_yaw_deg", round(d.bno_yaw_deg, 2))
            elif isinstance(d, P.TelemSensors):
                self.update("sensors.battery_v", round(d.battery_v, 2))
            elif isinstance(d, P.Health):
                self.update("health", {"uptime_ms": d.uptime_ms, "reset_cause": d.reset_cause,
                                       "bno_state": d.bno_state, "bno_resets": d.bno_resets,
                                       "tof_ok_mask": d.tof_ok_mask, "pca_ok": d.pca_ok, "brownouts": d.brownouts,
                                       "loop_us_max": d.loop_us_max, "firmware": d.fw + " (emulator)"})
                self.merge("link", {"up": d.link_up, "estop": d.estop, "firmware": d.fw + " (emulator)",
                                    "rx_bad_crc": d.rx_bad_crc, "age_s": 0.0})
            elif isinstance(d, dict) and "ack_seq" in d:
                self.emu_acks[d["ack_seq"]] = d["result"]

    # ------------------------------------------------------------------ state
    def _publish_state(self):
        pl = self.pl
        w, loc, m = pl.world, pl.loc, pl.mission
        tr = w.truth.pose
        self.push_truth(float(tr[0]), float(tr[1]), float(tr[2]))
        if loc.ekf is not None or loc.estimate is not None:
            mu, sd = loc.pose(), np.sqrt(np.diag(loc.cov()))
            self.push_pose(float(mu[0]), float(mu[1]), float(mu[2]), [float(v) for v in sd],
                           kind="ekf" if loc.ekf is not None else "estimate")
        else:
            self.update("pose", None)
        tc = loc.tilt_cal()
        st = loc.stats
        self.update("t", round(pl.t, 2))
        est = loc.status().get("estimate")
        self.update("loc", {"state": loc.state, "initialized": bool(loc.initialized), "estimate": est,
                            "fixes": st["fixes"],
                            "rejected": st["rejected"], "tof_fixes": st["tof_fixes"],
                            "edge_fixes": st.get("tof_edge_fixes", 0), "tilt_pitch_deg": round(tc[1], 3),
                            "tilt_roll_deg": round(tc[0], 3), "gains": [float(g) for g in loc.gains()],
                            "ambiguous": bool(loc.needs_disambiguation)})
        ms = m.status()
        ms["faults"] = sorted(pl.obs.faults)
        plan = ms.pop("plan")
        self.update("mission", ms)
        self.update("plan", plan)
        self.update("control", {"mode": "manual" if self.manual_mode else "auto", **self.manual.status()})
        self.update("picks", [{"slot": list(p["slot"]) if not isinstance(p["slot"], list) else p["slot"],
                               "class": p["class"], "confirmed": p["confirmed"], "veto": p.get("veto", False)}
                              for p in m.picks])
        pitch, roll = w.imu_tilt()
        tof = w.tof()
        self.merge("sensors", {"tof": {k: (None if v is None else round(v, 4)) for k, v in tof.items()},
                               "ir": {k: (v is not None and v < 0.08) for k, v in tof.items()},
                               "imu": {"pitch_deg": round(math.degrees(pitch), 3),
                                       "roll_deg": round(math.degrees(roll), 3),
                                       "rate_dps": round(math.degrees(w.gyro_z()), 3)},
                               "elevator": w.elevator_state(), "limits": w.limit_switches()})
        info = pl.last_info or {}
        self.merge("vision", {"fps": round(self.cam_rate.rate(), 1), "infer_ms": info.get("infer_ms"),
                              "total_ms": info.get("total_ms"),
                              "latency_ms": None if not info else round(1000 * pl.cfg.latency_s + info["total_ms"], 1),
                              "backend": pl.perc.backend,
                              "separator": pl.sep_seen[-1] if pl.sep_seen else None})
        sc = w.score()
        self.update("sim", {"score": sc["points"], "tally": sc["tally"], "violations": dict(w.violations),
                            "picks_ok": sum(1 for p in w.picks if p["outcome"] == "ok"), "seed": w.rnd.seed})
        self.update("link.estop", self.estopped)

    def _publish_overlay(self):
        pl = self.pl
        if pl.last_frame is not None and pl.loc.state == pl.loc.TRACKING:
            img, raw = pl.last_frame
            bgr = pl.perc.overlay(img, raw, pl.last_info)
        else:                       # not tracking: the perception loop is idle, show the raw camera
            bgr = cv2.cvtColor(pl.world.render_zed(), cv2.COLOR_RGB2BGR)
            cv2.putText(bgr, f"loc {pl.loc.state}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1,
                        cv2.LINE_AA)
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            self.set_jpeg(buf.tobytes())

    # ------------------------------------------------------------------ commands
    def mission(self, command, round_json=""):
        def do():
            pl = self.pl
            if command == "start":
                if self.estopped:
                    return False, "release the e-stop first"
                if pl.mission._gen is not None:
                    return False, "mission already running"
                self._set_control("auto")
                pl.mission.start(RoundInfo.from_dict(pl.world.round_info()), pl.t)
                return True, "started"
            if command == "stop":
                pl.mission.stop()
                return True, "stopped"
            if command == "reset":
                self._make()
                return True, f"new round, seed {self.opts['seed']}"
            if command in ("estop", "release"):
                return self._estop(command == "estop")
            if command in ("manual", "auto"):
                return self._set_control(command)
            return False, f"unknown command {command!r}"
        return self._call(do)

    def routine(self, name, params):
        def do():
            pl = self.pl
            if self.estopped:
                return False, "release the e-stop first"
            if pl.mission._gen is not None:
                return False, "the mission or a test is running: stop it first"
            self._set_control("auto")
            rnd = RoundInfo.from_dict(pl.world.round_info()) if name == "game_path" else None
            pl.mission.start_routine(name, pl.t, dict(params or {}), rnd)
            self.clear_trails()
            return True, f"test {name} started"
        try:
            return self._call(do)
        except RuntimeError as e:
            return False, str(e).split(": ", 1)[-1]

    def set_estimate(self, x, y, yaw, sd=None):
        def do():
            loc = self.pl.loc
            kw = {} if sd is None else {"sd": tuple(float(v) for v in sd)}
            loc.set_estimate(self.pl.t, [float(x), float(y), float(yaw)], **kw)
            return True, "re-initialised" if loc.state == loc.TRACKING else "estimate set"
        return self._call(do)

    def clear_estimate(self):
        def do():
            self.pl.loc.clear_estimate()
            return True, "estimate cleared"
        return self._call(do)

    def _estop(self, on):
        self.estopped = on
        self.pl.world.estop = on
        if on:
            self.pl.mission.stop()
        with self.emu_lock:
            self._emu_send(P.ESTOP, bytes([1 if on else 0]))
        self.update("link.estop", on)
        return True, "e-stop engaged" if on else "e-stop released"

    def estop(self, on):
        return self._call(lambda: self._estop(on))

    def drive(self, vx, vy, wz):
        self.jog = (float(vx), float(vy), float(wz))

    def _set_control(self, mode):
        on = mode == "manual"
        running = self.pl.mission._gen is not None
        if on != self.manual_mode:
            self.manual_mode = on
            self.pl.mission.paused = on
            self.manual.reset()
        self.update("control.mode", mode)
        if on:
            return True, "manual teleop" + (" (mission paused)" if running else "")
        return True, "autonomous" + (" (mission resumed)" if running else "")

    def set_control(self, mode):
        return self._call(lambda: self._set_control(mode))

    def teleop(self, vx, vy, wz):
        self.manual.set_input(time.monotonic(), vx, vy, wz)

    def test(self, name, args):
        try:
            mtype, payload = P.build_command(name, args)
        except ValueError as e:
            return {"ok": False, "message": str(e)}
        if mtype == P.ESTOP:
            ok, msg = self.estop(bool(payload[0]))
            return {"ok": ok, "message": msg}
        if name == "elevator" or (name == "servo_pose"):
            self._mirror_in_sim(name, args)
        with self.emu_lock:
            seq = self._emu_send(mtype, payload)
            if mtype != P.TEST:
                return {"ok": True, "message": "sent", "seq": seq}
            for _ in range(5):
                self.emu.tick(0.001)
                self._emu_poll()
                if seq in self.emu_acks:
                    break
            r = self.emu_acks.pop(seq, None)
        if r is None:
            return {"ok": False, "message": "no ACK from emulator"}
        return {"ok": r == P.ACK_OK, "message": ACK_NAMES.get(r, str(r)), "seq": seq, "result": r}

    def _mirror_in_sim(self, name, args):
        """Mechanism tests also move the simulated robot so the dashboard shows them."""
        def do():
            w = self.pl.world
            if name == "elevator" and args:
                w.command(*w.cmd_v, w.cmd_w, elevator="up" if float(args[0]) > 0 else "down")
            elif name == "servo_pose" and len(args) == 2:
                sid = {v: k for k, v in P.SERVO_IDS.items()}.get(int(args[0]))
                pose = int(args[1])
                if sid in ("intake_upper", "intake_lower"):
                    w.command(*w.cmd_v, w.cmd_w, **{sid: pose == 1})
                elif sid == "separator":
                    w.command(*w.cmd_v, w.cmd_w, separator={0: "neutral", 1: "left", 2: "right"}.get(pose, "neutral"))
                elif sid in ("benefit1", "benefit2"):
                    w.command(*w.cmd_v, w.cmd_w, doors={sid: pose == 1})
        try:
            self._call(do, timeout=5.0)
        except Exception:  # noqa: BLE001 - the emulator still answers the test
            pass

    def set_param(self, node, name, value):
        def do():
            perc = self.pl.perc
            if node == "vision" and name in ("tape_thr", "base_thr", "use_base"):
                setattr(perc, name, type(getattr(perc, name))(value))
                return True, "applied"
            if node == "vision" and name == "imu_level":
                self.pl.cfg.imu_level = bool(value)
                return True, "applied"
            if node == "mission" and name.startswith("teleop_") and hasattr(self.manual.teleop.cfg, name[7:]):
                setattr(self.manual.teleop.cfg, name[7:], float(value))
                return True, "applied"
            return False, "stored; applies after restart"
        return self._call(do)

    def set_round(self, round_dict):
        if "seed" in round_dict and len(round_dict) <= 2:
            self.opts["seed"] = int(round_dict["seed"])
            return self.mission("reset")
        return False, "the simulator draws its own round: send {\"seed\": n}"

    def zero(self, what):
        if what == "enc":
            return self.test("enc_zero", [])
        if what == "bno":
            return self.test("bno_reset", [])
        if what == "tilt":
            def do():
                s = np.array([self.pl.world.imu_tilt() for _ in range(50)])
                return [float(np.degrees(v)) for v in s.mean(axis=0)]
            pitch, roll = self._call(do)
            return {"ok": True, "message": "tilt zero measured", "pitch_deg": pitch, "roll_deg": roll}
        return {"ok": False, "message": f"unknown zero target {what!r}"}
