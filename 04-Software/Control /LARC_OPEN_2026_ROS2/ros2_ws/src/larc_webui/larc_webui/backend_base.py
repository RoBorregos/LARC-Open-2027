"""What the FastAPI server needs from the robot. Two implementations:

  RosBackend   (ros_backend.py)  the real graph: topics, services, parameters
  MockBackend  (mock_backend.py) no ROS: larc_core Pipeline (MuJoCo) + TeensyEmulator in a thread

Both fill the same JSON state (see empty_state) so the dashboard cannot tell them apart.
"""
from __future__ import annotations

import collections
import copy
import math
import threading
import time


def empty_state(mode: str) -> dict:
    return {
        "t": 0.0, "wall": time.time(), "mode": mode,
        "link": {"up": False, "estop": False, "age_s": None, "firmware": None, "rx_bad_crc": 0},
        # {x, y, yaw, sd: [sx, sy, syaw], kind}: kind "ekf" = tracking, "estimate" = dead reckoning from the
        # operator's "Set pose" estimate (no camera fix yet), "init" = the start-sector scan
        "pose": None,
        "truth": None,           # {x, y, yaw} (sim only)
        "trail": [],             # [[x, y], ...] EKF path
        "truth_trail": [],
        "plan": [],              # [[x, y, elevator, intake], ...]
        "loc": {"state": "idle", "initialized": False, "estimate": None, "fixes": 0, "rejected": 0, "tof_fixes": 0,
                "edge_fixes": 0, "tilt_pitch_deg": 0.0, "tilt_roll_deg": 0.0, "gains": [1.0, 1.0]},
        "mission": {"state": "IDLE", "detail": "", "elapsed": 0.0, "abort_reason": None, "score_estimate": 0,
                    "held": {"ripe": 0, "overripe": 0}, "deposited": {"ripe": 0, "overripe": 0},
                    "events": [], "faults": [], "current": None},
        "round": None,           # {beans: {trees}, pools, box_sectors, start_sector?}
        "picks": [],             # [{slot: [t, row, i], class, confirmed, veto}]
        "sensors": {"tof": {}, "ir": {}, "imu": {"pitch_deg": None, "roll_deg": None, "rate_dps": None},
                    "bno_yaw_deg": None, "battery_v": None, "elevator": "unknown",
                    "limits": {"top": False, "bottom": False}},
        "wheels": {"rpm": [0.0] * 4, "ticks": [0] * 4},
        "health": {},
        "vision": {"fps": 0.0, "infer_ms": None, "total_ms": None, "latency_ms": None, "backend": None,
                   "separator": None, "benefits": None},
        "sim": None,             # {score, violations, picks_ok}
        "jog": {"active": False, "vx": 0.0, "vy": 0.0, "wz": 0.0},
        # manual teleop (larc_core.teleop): mode auto | manual, heading lock state and the command sent
        "control": {"mode": "auto", "lock": "idle", "target_deg": None, "yaw_deg": None, "error_deg": None,
                    "source": None, "cmd": [0.0, 0.0, 0.0]},
    }


class RateMeter:
    def __init__(self, window=2.0):
        self.ts = collections.deque()
        self.window = window

    def tick(self, t=None):
        t = time.monotonic() if t is None else t
        self.ts.append(t)
        while self.ts and t - self.ts[0] > self.window:
            self.ts.popleft()

    def rate(self):
        if len(self.ts) < 2:
            return 0.0
        dt = self.ts[-1] - self.ts[0]
        return (len(self.ts) - 1) / dt if dt > 0 else 0.0


class Backend:
    """Thread-safe state + latest JPEG. Subclasses push data with update()/set_jpeg()."""

    mode = "base"
    TRAIL = 1500

    def __init__(self):
        self._lock = threading.Lock()
        self._state = empty_state(self.mode)
        self._trail = collections.deque(maxlen=self.TRAIL)
        self._truth_trail = collections.deque(maxlen=self.TRAIL)
        self._jpeg = None
        self._jpeg_id = 0
        self._jpeg_cv = threading.Condition()
        self.video_rate = RateMeter()

    # ------------------------------------------------------------------ data in
    def update(self, path: str, value):
        """update("sensors.tof", {...}) - dotted path into the state dict."""
        with self._lock:
            node = self._state
            keys = path.split(".")
            for k in keys[:-1]:
                node = node.setdefault(k, {})
            node[keys[-1]] = value

    def merge(self, path: str, values: dict):
        with self._lock:
            node = self._state
            for k in path.split("."):
                node = node.setdefault(k, {})
            node.update(values)

    def push_pose(self, x, y, yaw, sd=None, kind="ekf"):
        with self._lock:
            self._state["pose"] = {"x": x, "y": y, "yaw": yaw, "sd": list(sd) if sd is not None else None,
                                   "kind": kind}
            if not self._trail or math.hypot(x - self._trail[-1][0], y - self._trail[-1][1]) > 0.01:
                self._trail.append([round(x, 4), round(y, 4)])

    def push_truth(self, x, y, yaw):
        with self._lock:
            self._state["truth"] = {"x": x, "y": y, "yaw": yaw}
            if not self._truth_trail or math.hypot(x - self._truth_trail[-1][0], y - self._truth_trail[-1][1]) > 0.01:
                self._truth_trail.append([round(x, 4), round(y, 4)])

    def clear_trails(self):
        with self._lock:
            self._trail.clear()
            self._truth_trail.clear()

    def set_jpeg(self, data: bytes):
        with self._jpeg_cv:
            self._jpeg = data
            self._jpeg_id += 1
            self.video_rate.tick()
            self._jpeg_cv.notify_all()

    # ------------------------------------------------------------------ data out
    def state(self, trails=True) -> dict:
        with self._lock:
            s = copy.deepcopy(self._state)
            if trails:
                s["trail"] = list(self._trail)
                s["truth_trail"] = list(self._truth_trail)
        s["wall"] = time.time()
        s["vision"]["overlay_fps"] = round(self.video_rate.rate(), 1)
        return s

    def wait_jpeg(self, last_id: int, timeout=1.0):
        with self._jpeg_cv:
            self._jpeg_cv.wait_for(lambda: self._jpeg_id != last_id, timeout=timeout)
            return self._jpeg_id, self._jpeg

    # ------------------------------------------------------------------ commands (override)
    def start(self):
        pass

    def shutdown(self):
        pass

    def mission(self, command: str, round_json: str = "") -> tuple[bool, str]:
        raise NotImplementedError

    def estop(self, on: bool) -> tuple[bool, str]:
        raise NotImplementedError

    def routine(self, name: str, params: dict) -> tuple[bool, str]:
        """Start a robot test (larc_core.mission.ROUTINES: square | game_path | zed_cal). Its progress and
        result arrive in state["mission"]["routine"]."""
        return False, "not supported by this backend"

    def set_estimate(self, x: float, y: float, yaw: float, sd=None) -> tuple[bool, str]:
        """Operator pose estimate (map frame, yaw rad; sd = (sx m, sy m, syaw rad)). Before the camera has
        a fix the robot dead-reckons from it and the start scan searches around it."""
        return False, "not supported by this backend"

    def clear_estimate(self) -> tuple[bool, str]:
        return False, "not supported by this backend"

    def test(self, name: str, args: list) -> dict:
        raise NotImplementedError

    def drive(self, vx: float, vy: float, wz: float) -> None:
        raise NotImplementedError

    def set_control(self, mode: str) -> tuple[bool, str]:
        """mode "manual": teleop pre-empts the mission (paused); "auto": the mission owns /cmd_vel again."""
        raise NotImplementedError

    def teleop(self, vx: float, vy: float, wz: float) -> None:
        """Manual drive command (body frame, m/s and rad/s); wz == 0 holds the heading. Re-send at 10 Hz."""
        raise NotImplementedError

    def control_mode(self) -> str:
        with self._lock:
            return self._state["control"].get("mode", "auto")

    def set_param(self, node: str, name: str, value) -> tuple[bool, str]:
        """Apply a parameter to the running node (live params only)."""
        return False, "not supported by this backend"

    def set_round(self, round_dict: dict) -> tuple[bool, str]:
        return False, "not supported by this backend"

    def zero(self, what: str) -> dict:
        raise NotImplementedError


class JogWatchdog:
    """Deadman for the omni jog: the browser re-sends the jog command every 100 ms while a key or
    the joystick is held; if nothing arrives for `timeout` s the robot is commanded to zero."""

    def __init__(self, backend: Backend, timeout=0.3, rate=20.0):
        self.b, self.timeout, self.rate = backend, timeout, rate
        self.last = 0.0
        self.active = False
        self.cmd = (0.0, 0.0, 0.0)
        self.lock = threading.Lock()
        self.alive = True
        self.th = threading.Thread(target=self._run, daemon=True, name="jog-watchdog")
        self.th.start()

    def jog(self, vx, vy, wz):
        lim = (0.5, 0.5, 2.0)
        vx, vy, wz = (max(-l, min(l, float(v))) for v, l in zip((vx, vy, wz), lim))
        with self.lock:
            self.last = time.monotonic()
            self.cmd = (vx, vy, wz)
            self.active = any(abs(v) > 1e-6 for v in self.cmd)
        self.b.drive(*self.cmd)
        self.b.update("jog", {"active": self.active, "vx": vx, "vy": vy, "wz": wz})
        return self.cmd

    def _run(self):
        while self.alive:
            time.sleep(1.0 / self.rate)
            with self.lock:
                if not self.active:
                    continue
                expired = time.monotonic() - self.last > self.timeout
                cmd = self.cmd
                if expired:
                    self.active = False
                    self.cmd = (0.0, 0.0, 0.0)
            if expired:
                self.b.drive(0.0, 0.0, 0.0)
                self.b.update("jog", {"active": False, "vx": 0.0, "vy": 0.0, "wz": 0.0})
            else:
                self.b.drive(*cmd)          # keep the bridge's 0.3 s cmd timeout fed

    def stop(self):
        self.alive = False
