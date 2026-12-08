"""MissionCore: the round state machine (port of sim/run.py `Run.mission()`), tick-driven.

`step(obs)` is called at the control rate (50-100 Hz) with the latest observation and
returns a `Command` (body velocity, actuator targets, localization requests). Internally the
mission is one coroutine, so it reads like the validated blocking sequence:

  INIT (elevator up 9 s + +-50 deg scan) -> TO_TREES (pool-free lane) -> PICK (per waypoint,
  elevator changes) -> RETURN (lane to the boxes) -> DEPOSIT (red / blue, rear to the box)
  -> SECOND_SWEEP (if time is left) -> DEPOSIT -> DONE

Design-review fixes built in:
- a critical fault (Teensy link, camera, localization) during picking does NOT stop the
  robot: picking is aborted and the robot goes to deposit what it holds;
- the intake uses *all* bean candidates with a green veto, and the flap hold is distance
  based (retracted once the robot has moved flap_hold_m from the pick point);
- the spare time is used for a second sweep over the slots whose pick was not confirmed;
- the sorting direction comes only from SortingTable (sorting.py).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from typing import Optional

import numpy as np

from .bean_map import COLOR_CLASS, BeanMap, Slot
from .field_geometry import FIELD_Y
from .localizer import se2_between, se2_compose, wrap
from .planner import RobotConfig, Waypoint, plan
from .sorting import SortingTable
from .world import POOL_SECTION, SIM_FIELD, box_rect
from . import zed_calib

ROUTINES = ("square", "game_path", "zed_cal")

INIT_S = 9.0                 # elevator raise (StateMachineConfig.h kElevatorUpMs)
# init: turn in place to +-90 deg. The ZED looks backwards and level, so from the start sector it sees
# no tape facing the trees; turned sideways it sees the sector's dividers, the processing line and
# the perimeter (the front 45 deg mount used +-50).
SCAN_DEG = 90.0


@dataclass
class MissionConfig:
    travel_speed: float = 0.35
    near_speed: float = 0.15
    max_time: float = 480.0          # 8 min round
    return_reserve_s: float = 40.0   # leave the trees with this much time left
    robot_half: float = 0.20
    intake_x: float = 0.21
    pick_s: float = 1.2
    elevator_move_s: float = 9.0
    elevator_timeout_s: float = 13.0
    door_open_s: float = 2.5         # ServoConfig kDoorOpenMs
    flap_hold_m: float = 0.012       # distance-based flap hold (was 0.5 s)
    green_veto_m: float = 0.045      # a green candidate this close (lateral) to the mouth vetoes
    second_sweep: bool = True
    sweep_min_time_s: float = 60.0
    sep_confirm_frames: int = 2      # VisionConfig kConfirmFrames
    sep_hold_s: float = 0.8
    sep_rearm_s: float = 0.4         # ServoConfig kRearmMs
    fault_grace_s: float = 0.5       # LinkManager timeout
    loc_lost_sd: float = 0.06        # pose 1-sigma (m) above which localization counts as lost
    scan_deg: float = SCAN_DEG
    init_s: float = INIT_S


@dataclass
class RoundInfo:
    beans: BeanMap
    pools: list
    box_sectors: dict                # {"red": sector, "blue": sector}

    @classmethod
    def from_dict(cls, d):
        return cls(BeanMap(d["beans"]["trees"] if "trees" in d.get("beans", {}) else d["beans"]),
                   list(d.get("pools", [])), dict(d["box_sectors"]))

    def to_dict(self):
        return {"beans": {"trees": self.beans.trees}, "pools": list(self.pools),
                "box_sectors": dict(self.box_sectors)}


@dataclass
class Observation:
    t: float
    pose: np.ndarray = field(default_factory=lambda: np.zeros(3))
    pose_sd: np.ndarray = field(default_factory=lambda: np.full(3, 1.0))
    yaw_rate: float = 0.0
    loc_state: str = "idle"
    loc_shots: int = 0
    loc_ambiguous: bool = False
    elevator: str = "unknown"        # "up" | "down" | "moving" | "unknown"
    separator_colors: list = field(default_factory=list)   # colours seen by the separator cam this tick
    bean_candidates: list = field(default_factory=list)    # [{"color", "dy", "dz"}] at the intake
    faults: set = field(default_factory=set)               # {"link", "camera", "imu", ...}
    # chassis-only dead reckoning (wheel encoders + gyro), arbitrary origin; None = not available
    odom: Optional[np.ndarray] = None
    # ZED SDK positional tracking of the camera centre: (x, y, z, yaw, pitch, roll) in its
    # gravity-aligned (floor-aligned) world, and the stamp of that pose; None = not available
    zed_pose: Optional[np.ndarray] = None
    zed_t: Optional[float] = None


@dataclass
class Command:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    elevator: Optional[str] = None   # target level
    intake_upper: bool = False
    intake_lower: bool = False
    separator: str = "neutral"       # physical side: "neutral" | "left" | "right"
    doors: dict = field(default_factory=lambda: {"benefit1": False, "benefit2": False})
    loc_requests: list = field(default_factory=list)
    state: str = "IDLE"
    detail: str = ""


class _Abort(Exception):
    """Raised inside the coroutine to leave picking and go deposit."""


class MissionCore:
    def __init__(self, cfg: MissionConfig | None = None, sorting: SortingTable | None = None,
                 field_cfg=SIM_FIELD, robot_cfg: RobotConfig | None = None):
        self.cfg = cfg or MissionConfig()
        self.sort = sorting or SortingTable()
        self.field = field_cfg
        c = self.cfg
        self.rc = robot_cfg or RobotConfig(intake_offset={"lower": (c.intake_x, 0.0), "upper": (c.intake_x, 0.0)},
                                           pick_s=c.pick_s, elevator_move_s=c.elevator_move_s)
        self.round: Optional[RoundInfo] = None
        # Manual teleop pre-empts the mission: while paused the coroutine is not stepped and the mission
        # clock is frozen, so on resume the goto / hold timeouts and the time budget carry on where they
        # stopped instead of all expiring at once. Survives reset()/start(); the owner clears it.
        self.paused = False
        self.reset()

    def reset(self):
        self._gen = None
        self.obs = Observation(0.0)
        self.state, self.detail = "IDLE", ""
        self.t0 = None
        self.act = {"elevator": None, "upper": False, "lower": False, "separator": "neutral",
                    "doors": {"benefit1": False, "benefit2": False}}
        self.req = []
        self.events = []
        self.picks = []              # {"slot", "class", "t", "confirmed"}
        self.held = {"ripe": 0, "overripe": 0, "green": 0}
        self.deposited = {"ripe": 0, "overripe": 0}
        self.plan_wps: list[Waypoint] = []
        self.current_wp: Optional[Waypoint] = None
        self.abort_reason = None
        self.estop = False
        self.done = False
        self._sep = {"last": None, "count": 0, "side_until": -1.0, "rearm_until": -1.0, "seen_none": True}
        self._fault_since = {}
        self._pending_confirm = None
        self._flap_origin = None
        self._pause_t = None         # raw obs.t when the current pause began
        self._paused_total = 0.0     # raw seconds spent paused (excluded from the mission clock)
        self.dry = False             # game-path test: drive the mission's path, no actuators, no scoring
        self.routine = None          # {"name", "params", "status", "result", ...} of the running test

    # ------------------------------------------------------------------ control
    def start(self, round_info: RoundInfo, t: float):
        self.reset()
        self.round = round_info
        self.t0 = t
        self._gen = self._run()
        self._event("mission started")

    def start_routine(self, name: str, t: float, params: dict | None = None,
                      round_info: RoundInfo | None = None):
        """Robot tests run by the same coroutine machinery as the mission (pause, e-stop, stop):
          square     chassis only: a strafed square on wheel odometry + gyro, heading locked
          game_path  the mission's route (init scan, lanes, every pick pose, box poses) with the ZED
                     localization, no elevator / intakes / doors
          zed_cal    ZED position calibration: spin both ways + drive forward / back, ZED SDK poses
        """
        if name not in ROUTINES:
            raise ValueError(f"unknown routine {name!r} (one of {', '.join(ROUTINES)})")
        if name == "game_path" and round_info is None:
            raise ValueError("game_path needs the round (bean map, pools, boxes)")
        self.reset()
        self.obs = Observation(t)
        self.round = round_info
        self.t0 = t
        self.routine = {"name": name, "params": dict(params or {}), "status": "running", "result": None}
        self.dry = name == "game_path"
        self._gen = {"square": self._square, "game_path": self._game_path, "zed_cal": self._zed_cal}[name]()
        self.events.append((0.0, f"test {name} started"))   # (_event is a coroutine step)

    def _routine_done(self, status: str, result: dict | None = None):
        if self.routine is not None:
            self.routine["status"] = status
            if result is not None:
                self.routine["result"] = result

    def stop(self):
        """Operator stop (WebUI / e-stop): halt and park actuators. Not used for faults."""
        self._gen = None
        if self.routine is not None and self.routine["status"] == "running":
            self.routine["status"] = "stopped"
        self.state = "STOPPED"
        self.act.update({"upper": False, "lower": False, "separator": "neutral",
                         "doors": {"benefit1": False, "benefit2": False}})

    @property
    def elapsed(self):
        return 0.0 if self.t0 is None else self.obs.t - self.t0

    def _event(self, msg):
        self.events.append((round(self.elapsed, 2), msg))

    def _mission_time(self, obs: Observation) -> Observation:
        if self.paused and self._pause_t is None:
            self._pause_t = obs.t
        elif not self.paused and self._pause_t is not None:
            self._paused_total += max(obs.t - self._pause_t, 0.0)
            self._pause_t = None
        shift = self._paused_total + (obs.t - self._pause_t if self._pause_t is not None else 0.0)
        return replace(obs, t=obs.t - shift) if shift else obs

    def step(self, obs: Observation) -> Command:
        obs = self._mission_time(obs)
        self.obs = obs
        self.req = []
        self._separator_logic()
        self._track_faults()
        v = (0.0, 0.0, 0.0)
        if self._gen is not None and not self.estop and not self.paused:
            try:
                v = next(self._gen)
            except StopIteration:
                self._gen = None
                self.done = True
                self.state = "DONE"
        self._flap_logic()
        return Command(vx=v[0], vy=v[1], wz=v[2], elevator=self.act["elevator"],
                       intake_upper=self.act["upper"], intake_lower=self.act["lower"],
                       separator=self._separator_cmd(), doors=dict(self.act["doors"]),
                       loc_requests=list(self.req), state=self.state, detail=self.detail)

    # ------------------------------------------------------------------ separator (bean sorting)
    def _separator_logic(self):
        """Confirm a colour over N separator frames, then route it with the sorting table."""
        s, c, t = self._sep, self.cfg, self.obs.t
        for col in self.obs.separator_colors:
            if col in (None, "none", "empty"):
                s["last"], s["count"] = None, 0
                if t >= s["side_until"]:
                    s["seen_none"] = True
                continue
            s["count"] = s["count"] + 1 if col == s["last"] else 1
            s["last"] = col
            if s["count"] >= c.sep_confirm_frames and s["seen_none"] and t >= s["rearm_until"]:
                cls = COLOR_CLASS.get(col, "unknown")
                side = self.sort.side_for_color(col)
                s["side"] = side
                s["side_until"] = t + c.sep_hold_s
                s["rearm_until"] = t + c.sep_hold_s + c.sep_rearm_s
                s["seen_none"] = False
                if cls in self.held:
                    self.held[cls] += 1
                if self._pending_confirm is not None:
                    self._pending_confirm["confirmed"] = cls
                    self._pending_confirm = None
                self._event(f"separator: {col} -> {side}")

    def _separator_cmd(self):
        s = self._sep
        if self.obs.t < s.get("side_until", -1.0):
            return s.get("side", "neutral")
        return "neutral"

    def _flap_logic(self):
        """Distance-based flap hold: retract once the robot moved flap_hold_m from the pick."""
        if self._flap_origin is None:
            return
        d = float(np.linalg.norm(self.obs.pose[:2] - self._flap_origin[:2]))
        if d > self.cfg.flap_hold_m or self.obs.t > self._flap_origin[2]:
            self.act["upper"] = self.act["lower"] = False
            self._flap_origin = None

    # ------------------------------------------------------------------ faults
    def _track_faults(self):
        t = self.obs.t
        cur = set(self.obs.faults)
        if self.obs.loc_state == "tracking" and float(np.max(self.obs.pose_sd[:2])) > self.cfg.loc_lost_sd:
            cur.add("localization")
        for f in list(self._fault_since):
            if f not in cur:
                del self._fault_since[f]
        for f in cur:
            self._fault_since.setdefault(f, t)

    def critical_fault(self):
        t = self.obs.t
        for f, t0 in self._fault_since.items():
            if f in ("link", "camera", "localization", "imu") and t - t0 >= self.cfg.fault_grace_s:
                return f
        return None

    def _check_abort(self):
        f = self.critical_fault()
        if f is not None:
            self.abort_reason = f
            self._event(f"FAULT {f}: abort picking -> deposit")
            raise _Abort(f)
        if self.elapsed > self.cfg.max_time - self.cfg.return_reserve_s:
            self.abort_reason = "time"
            self._event("out of time, returning")
            raise _Abort("time")

    # ------------------------------------------------------------------ motion primitives
    def _control(self, target, vmax, src="loc"):
        mu = self.obs.pose if src == "loc" else self.obs.odom
        e = np.array(target[:2]) - mu[:2]
        d = float(np.linalg.norm(e))
        speed = min(vmax, math.sqrt(2 * 0.5 * d), 2.5 * d)
        if d < 0.002:
            speed = 0.0
        vw = e / d * speed if d > 1e-9 else np.zeros(2)
        c, s = math.cos(mu[2]), math.sin(mu[2])
        vb = (c * vw[0] + s * vw[1], -s * vw[0] + c * vw[1])
        eth = wrap(target[2] - mu[2])
        w = float(np.clip(2.5 * eth, -0.8, 0.8)) if abs(eth) > math.radians(0.15) else 0.0
        return vb, w, d, eth

    def _hold(self, seconds, check=False):
        end = self.obs.t + seconds
        while self.obs.t < end:
            if check:
                self._check_abort()
            yield (0.0, 0.0, 0.0)

    def _goto(self, target, vmax, precise=False, timeout=25.0, check=False, src="loc"):
        end = self.obs.t + timeout
        settle = 0.0
        last = self.obs.t
        while self.obs.t < end:
            if check:
                self._check_abort()
            if "link" in self.obs.faults:          # Teensy is in safe stop: wait, then resume
                yield (0.0, 0.0, 0.0)
                continue
            vb, w, d, eth = self._control(target, vmax, src)
            self._track_heading(eth)
            dt = max(self.obs.t - last, 0.0)
            last = self.obs.t
            if not precise and d < 0.04:
                return True
            if precise and d < 0.004 and abs(eth) < math.radians(0.4):
                settle += dt
                if settle > 0.35:
                    return True
                yield (0.0, 0.0, 0.0)
            else:
                settle = 0.0
                yield (vb[0], vb[1], w)
        self._event(f"goto timeout {np.round(target, 3).tolist()}")
        return False

    def _track_heading(self, eth):
        r = self.routine
        if r is not None and r.get("track_heading"):
            r["max_heading_err"] = max(r.get("max_heading_err", 0.0), abs(eth))

    def _elevator(self, level):
        if self.dry:                               # game-path test: the mechanisms stay where they are
            return
        if self.obs.elevator == level and self.act["elevator"] == level:
            return
        self.act["elevator"] = level
        self.detail = f"elevator -> {level}"
        end = self.obs.t + self.cfg.elevator_timeout_s
        t_cmd = self.obs.t
        while self.obs.t < end:
            # Without feedback (unknown) fall back to the open-loop time, as the firmware does.
            if self.obs.elevator == level and self.obs.t - t_cmd > 0.2:
                return
            if self.obs.elevator == "unknown" and self.obs.t - t_cmd >= self.cfg.elevator_move_s:
                return
            yield (0.0, 0.0, 0.0)
        self._event(f"elevator {level} timeout")

    def _lane(self, y_from, y_to):
        free = [k for k in range(5) if k not in self.round.pools]
        centers = {k: (k + 0.5) * POOL_SECTION for k in free}
        return min(centers.values(), key=lambda c: abs(c - y_from) + abs(c - y_to))

    # ------------------------------------------------------------------ phases
    def _init(self):
        """Elevator goes up (9 s): calibrate gyro bias while still, then turn in place to
        +-scan_deg so the neighbouring dividers come into view, and find the start sector."""
        self.state = "INIT"
        if not self.dry:
            self.act["elevator"] = "up"
        self.req.append("begin_init")
        yield (0.0, 0.0, 0.0)
        scan = math.radians(self.cfg.scan_deg)
        stages = [(0.0, 1.2), (scan, 0.0), (-scan, 0.0), (0.0, 0.0)]       # (heading, earliest time)
        for heading, earliest in stages:
            self.detail = f"scan {math.degrees(heading):+.0f} deg"
            hold = 0.0
            last = self.obs.t
            while True:
                eth = heading - self.obs.pose[2]
                dt = self.obs.t - last
                last = self.obs.t
                turning = abs(eth) > math.radians(0.5)
                if not turning and self.elapsed >= earliest and abs(self.obs.yaw_rate) < 5e-3:
                    hold += dt
                else:
                    hold = 0.0
                if hold > 0.3:
                    break
                yield (0.0, 0.0, float(np.clip(2.5 * eth, -0.8, 0.8)) if turning else 0.0)
            for k in range(2):                       # two frames per heading
                n0 = self.obs.loc_shots
                self.req.append("shot")
                end = self.obs.t + 1.0
                while self.obs.loc_shots <= n0 and self.obs.t < end:
                    yield (0.0, 0.0, 0.0)
                if k == 0:
                    yield from self._hold(0.15)
        while self.elapsed < self.cfg.init_s and not self.dry:     # the elevator raise takes init_s
            yield (0.0, 0.0, 0.0)
        self.req.append("finish_init")
        end = self.obs.t + 2.0
        while self.obs.loc_state != "tracking" and self.obs.t < end:
            yield (0.0, 0.0, 0.0)
        if self.obs.loc_state != "tracking":
            self._event("init failed: localization not tracking")
        self._event(f"init done pose {np.round(self.obs.pose, 3).tolist()}")

    def _disambiguate(self):
        self.detail = "disambiguate start sector"
        yield from self._hold(0.3)
        self.req.append("disambiguate")
        end = self.obs.t + 3.0
        while self.obs.loc_ambiguous and self.obs.t < end:
            yield (0.0, 0.0, 0.0)

    def _pick(self, wp: Waypoint):
        self.current_wp = wp
        self.detail = f"pick tree {wp.slot.tree} {wp.slot.row} slot {wp.slot.slot} ({wp.expected_color})"
        target = (wp.robot_x, wp.robot_y, 0.0)
        reached = yield from self._goto(target, self.cfg.near_speed, precise=True, check=True)
        if self.dry:                               # game-path test: record the visit, no pick
            err = np.asarray(self.obs.pose[:2]) - np.asarray(target[:2])
            self.routine.setdefault("visits", []).append(
                {"slot": [wp.slot.tree, wp.slot.row, wp.slot.slot], "reached": bool(reached),
                 "t": round(self.elapsed, 2), "err_mm": round(1000 * float(np.linalg.norm(err)), 1),
                 "sd_mm": round(1000 * float(np.max(self.obs.pose_sd[:2])), 1)})
            yield from self._hold(0.4, check=True)
            return
        veto = self._green_veto(wp.intake)
        rec = {"slot": [wp.slot.tree, wp.slot.row, wp.slot.slot], "class": wp.expected_class,
               "color": wp.expected_color, "t": round(self.elapsed, 2), "reached": bool(reached),
               "confirmed": None, "veto": veto}
        self.picks.append(rec)
        if veto:
            self._event(f"green veto at {rec['slot']}: {veto}")
            return
        self.act[wp.intake] = True
        self._pending_confirm = rec
        yield from self._hold(self.cfg.pick_s * 0.5)
        # Flap stays out until the robot has moved flap_hold_m (or pick_s/2 more has passed).
        self._flap_origin = np.array([self.obs.pose[0], self.obs.pose[1], self.obs.t + self.cfg.pick_s * 0.5])
        yield from self._hold(self.cfg.pick_s * 0.5)

    def _green_veto(self, intake=None):
        """All intake candidates: veto when any green bean sits inside the capture gate, or the
        target itself is seen green (bean map wrong)."""
        for c in self.obs.bean_candidates:
            if intake is not None and c.get("intake", intake) != intake:
                continue
            if c.get("color") == "green" and abs(float(c.get("dy", 1.0))) < self.cfg.green_veto_m:
                return f"green at dy={1000 * float(c['dy']):+.0f} mm"
        return None

    def _sweep(self, wps):
        """Drive to the trees on a pool-free lane and pick the waypoints. Returns on abort."""
        c = self.cfg
        self.state = "TO_TREES"
        mu = self.obs.pose
        first_y = wps[0].robot_y if wps else FIELD_Y / 2
        lane = self._lane(mu[1], first_y)
        if mu[0] < 0.9:
            yield from self._goto((0.95, mu[1], 0.0), c.travel_speed, check=True)
        if self.obs.loc_ambiguous:
            yield from self._disambiguate()
            lane = self._lane(self.obs.pose[1], first_y)
        yield from self._goto((0.95, lane, 0.0), c.travel_speed, check=True)
        yield from self._goto((2.10, lane, 0.0), c.travel_speed, check=True)
        self.state = "PICK"
        level = self.obs.elevator if self.obs.elevator in ("up", "down") else "up"
        last_tree = None
        for wp in wps:
            self._check_abort()
            if wp.elevator != level:
                yield from self._goto((wp.robot_x - 0.10, self.obs.pose[1], 0.0), c.near_speed, check=True)
                yield from self._elevator(wp.elevator)
                level = wp.elevator
            if wp.slot.tree != last_tree:
                yield from self._goto((wp.robot_x - 0.10, wp.robot_y, 0.0), c.travel_speed, check=True)
                last_tree = wp.slot.tree
            yield from self._pick(wp)
        self.current_wp = None

    def _return_and_deposit(self):
        c = self.cfg
        self.state = "RETURN"
        self.act["upper"] = self.act["lower"] = False
        mu = self.obs.pose
        boxes_y = [(box_rect(s)[2] + box_rect(s)[3]) / 2 for s in self.round.box_sectors.values()]
        lane2 = self._lane(mu[1], float(np.mean(boxes_y)))
        if mu[0] > 1.9:
            yield from self._goto((min(mu[0], 2.10), mu[1], 0.0), c.near_speed)
            yield from self._goto((2.10, lane2, 0.0), c.travel_speed)
        yield from self._goto((0.95, lane2, 0.0), c.travel_speed)
        order = sorted(self.round.box_sectors, key=lambda col: abs(
            (box_rect(self.round.box_sectors[col])[2] + box_rect(self.round.box_sectors[col])[3]) / 2 - lane2))
        for color in order:
            yield from self._deposit(color)

    def _deposit(self, color):
        c = self.cfg
        self.state = "DEPOSIT"
        self.detail = f"deposit {color}"
        bx0, bx1, by0, by1 = box_rect(self.round.box_sectors[color])
        cy = (by0 + by1) / 2
        yield from self._goto((1.0, cy, 0.0), c.travel_speed)
        yield from self._goto((bx1 + c.robot_half + 0.03, cy, 0.0), c.near_speed, precise=True)
        if self.dry:                               # game-path test: reach the box pose, no doors
            self.routine.setdefault("boxes", []).append(
                {"color": color, "t": round(self.elapsed, 2),
                 "pose": [round(float(v), 3) for v in self.obs.pose[:2]]})
            yield from self._hold(0.5)
            yield from self._goto((1.0, cy, 0.0), c.near_speed)
            return
        door = self.sort.door_for_box(color)
        self.act["doors"][door] = True
        yield from self._hold(c.door_open_s)
        self.act["doors"][door] = False
        yield from self._hold(0.3)
        cls = self.sort.class_for_box(color)
        self.deposited[cls] += self.held[cls]
        self.held[cls] = 0
        self._event(f"deposit {color} via {door}")
        yield from self._goto((1.0, cy, 0.0), c.near_speed)

    def _remaining(self, done_slots):
        b = self.round.beans
        return [s for s in b.pickable() if (s.tree, s.row, s.slot) not in done_slots]

    # ------------------------------------------------------------------ robot tests
    def _square(self):
        """Chassis only: a square strafed on wheel odometry + gyro with the heading locked to the
        start yaw (forward, left, back, right: the robot never turns). Camera localization, if it is
        tracking, only measures the result (how far the square really closed)."""
        p = self.routine["params"]
        side = float(np.clip(p.get("side", 0.5), 0.1, 1.5))
        speed = float(np.clip(p.get("speed", 0.2), 0.05, 0.4))
        laps = int(np.clip(p.get("laps", 1), 1, 10))
        sgn = -1.0 if str(p.get("direction", "left")) == "right" else 1.0
        self.state = "TEST_SQUARE"
        yield (0.0, 0.0, 0.0)
        if self.obs.odom is None:
            self._event("square: no wheel odometry")
            self._routine_done("failed", {"error": "no wheel odometry (/wheel/odom)"})
            self.state = "DONE"
            yield (0.0, 0.0, 0.0)
            return
        yield from self._hold(1.5)                 # still: the localization's ZUPT re-zeroes the gyro bias
        o0 = np.array(self.obs.odom, float)
        loc0 = np.array(self.obs.pose, float) if self.obs.loc_state == "tracking" else None
        corners = [(side, 0.0), (side, sgn * side), (0.0, sgn * side), (0.0, 0.0)]
        r = self.routine
        r["track_heading"] = True
        r["corners"] = []
        ok = True
        for lap in range(laps):
            for k, (cx, cy) in enumerate(corners):
                self.detail = f"square lap {lap + 1}/{laps} leg {k + 1}/4"
                tgt = se2_compose(o0, np.array([cx, cy, 0.0]))
                reached = yield from self._goto(tgt, speed, precise=True, timeout=10.0 + 3 * side / speed,
                                                src="odom")
                rel = se2_between(o0, np.asarray(self.obs.odom, float))
                r["corners"].append({"lap": lap + 1, "leg": k + 1, "reached": bool(reached),
                                     "odom": [round(float(rel[0]), 4), round(float(rel[1]), 4),
                                              round(math.degrees(rel[2]), 2)]})
                ok &= bool(reached)
        yield from self._hold(0.5)
        end = se2_between(o0, np.asarray(self.obs.odom, float))
        res = {"side": side, "speed": speed, "laps": laps, "direction": "right" if sgn < 0 else "left",
               "odom_close_mm": round(1000 * float(np.hypot(end[0], end[1])), 1),
               "odom_yaw_deg": round(math.degrees(end[2]), 2),
               "max_heading_err_deg": round(math.degrees(r.get("max_heading_err", 0.0)), 2),
               "corners": r["corners"]}
        if loc0 is not None and self.obs.loc_state == "tracking":
            d = se2_between(loc0, np.array(self.obs.pose, float))
            res["camera_close_mm"] = round(1000 * float(np.hypot(d[0], d[1])), 1)
            res["camera_yaw_deg"] = round(math.degrees(d[2]), 2)
        r.pop("track_heading", None)
        self._event(f"square done: odometry closes {res['odom_close_mm']} mm, heading err max "
                    f"{res['max_heading_err_deg']} deg")
        self._routine_done("done" if ok else "incomplete", res)
        self.state = "DONE"
        self.detail = ""
        yield (0.0, 0.0, 0.0)

    def _game_path(self):
        """The mission's route with the ZED localization and no mechanisms: init scan (skipped when
        localization already tracks, e.g. from a WebUI pose estimate), the pool-free lane, every pick
        pose of the plan, the lane back and both box poses. Faults abort to the boxes as in a round."""
        r = self.routine
        if self.obs.loc_state != "tracking":
            yield from self._init()
            r["init"] = {"tracking": self.obs.loc_state == "tracking",
                         "pose": [round(float(v), 3) for v in self.obs.pose]}
            if self.obs.loc_state != "tracking":
                self._routine_done("failed", {"error": "localization did not start (set a pose estimate?)",
                                              **self._path_summary()})
                self.state = "DONE"
                yield (0.0, 0.0, 0.0)
                return
        wps = plan(self.round.beans, self.field, self.rc, start_elevator="up", start_y=self.obs.pose[1])
        self.plan_wps = wps
        try:
            yield from self._sweep(wps)
        except _Abort:
            pass
        yield from self._return_and_deposit()
        status = "done" if not self.abort_reason else f"aborted ({self.abort_reason})"
        self._routine_done(status, self._path_summary())
        self._event(f"game path {status}")
        self.state = "DONE"
        self.detail = ""
        yield (0.0, 0.0, 0.0)

    def _path_summary(self):
        r = self.routine
        v = r.get("visits", [])
        reached = [x for x in v if x["reached"]]
        return {"waypoints": len(self.plan_wps), "visited": len(v), "reached": len(reached),
                "max_sd_mm": max((x["sd_mm"] for x in v), default=None),
                "abort_reason": self.abort_reason, "boxes": r.get("boxes", []), "visits": v,
                "time_s": round(self.elapsed, 1)}

    def _zed_cal(self):
        """ZED position calibration: spin CCW then CW (turns each) at spin_rate, then drive drive_m
        forward and back with the heading held, recording the ZED SDK camera pose with the wheel
        odometry; zed_calib.calibrate fits x, y, z, yaw, pitch, roll of the camera centre."""
        p = self.routine["params"]
        rate = float(np.clip(p.get("spin_rate", 0.5), 0.15, 1.5))
        turns = float(np.clip(p.get("turns", 1.25), 0.75, 4.0))
        drive = float(np.clip(p.get("drive_m", 0.3), 0.0, 0.8))
        mount_yaw = float(p.get("mount_yaw_deg", 180.0))
        centered = bool(p.get("assume_centered", False))
        self.state = "TEST_ZED_CAL"
        samples = []
        last_zt = [None]

        def sample(phase):
            zp, zt = self.obs.zed_pose, self.obs.zed_t
            if zp is None or zt == last_zt[0]:
                return
            last_zt[0] = zt
            samples.append({"t": float(zt if zt is not None else self.obs.t), "phase": phase,
                            "cam": [float(v) for v in zp],
                            "odom": None if self.obs.odom is None else [float(v) for v in self.obs.odom]})

        yield from self._hold(1.0)
        if self.obs.zed_pose is None:
            self._event("zed_cal: no ZED SDK pose")
            self._routine_done("failed", {"error": "no ZED SDK pose (/zed/pose: zed_wrapper positional tracking)"})
            self.state = "DONE"
            yield (0.0, 0.0, 0.0)
            return
        for phase, sgn in (("ccw", 1.0), ("cw", -1.0)):
            self.detail = f"spin {phase} {turns:.2f} turns"
            turned, prev = 0.0, float(self.obs.zed_pose[3])
            end = self.obs.t + 2 * math.pi * turns / rate + 15.0
            while turned < 2 * math.pi * turns and self.obs.t < end:
                sample(phase)
                yaw = float(self.obs.zed_pose[3])
                turned += abs(wrap(yaw - prev))
                prev = yaw
                yield (0.0, 0.0, sgn * rate)
            self.detail = "settle"
            yield from self._hold(1.0)
        if drive > 0 and self.obs.odom is not None:
            o0 = np.array(self.obs.odom, float)
            for phase, dx in (("fwd", drive), ("back", 0.0)):
                self.detail = f"drive {phase}"
                tgt = se2_compose(o0, np.array([dx, 0.0, 0.0]))
                end = self.obs.t + 10.0 + 3 * drive / 0.15
                while self.obs.t < end:
                    sample(phase)
                    vb, w, d, _ = self._control(tgt, 0.15, "odom")
                    if d < 0.01:
                        break
                    yield (vb[0], vb[1], w)
                yield from self._hold(0.6)
        try:
            res = zed_calib.calibrate(samples, mount_yaw, centered)
        except (ValueError, np.linalg.LinAlgError) as e:
            self._routine_done("failed", {"error": str(e), "samples": len(samples)})
        else:
            self._event(f"zed_cal: x {res['x']} y {res['y']} z {res['z']} yaw {res['yaw_deg']}")
            self._routine_done("done" if res["ok"] else "check", res)
        self.state = "DONE"
        self.detail = ""
        yield (0.0, 0.0, 0.0)

    def _run(self):
        c = self.cfg
        yield from self._init()
        wps = plan(self.round.beans, self.field, self.rc, start_elevator="up")
        self.plan_wps = wps
        for sweep in (1, 2, 3):
            if sweep > 1:
                done = {tuple(p["slot"]) for p in self.picks if p["confirmed"] in ("ripe", "overripe")}
                vetoed = {tuple(p["slot"]) for p in self.picks if p["veto"]}
                left = [s for s in self._remaining(done) if (s.tree, s.row, s.slot) not in vetoed]
                time_left = c.max_time - self.elapsed
                if not c.second_sweep or not left or time_left < c.sweep_min_time_s + c.return_reserve_s:
                    break
                why = "resume after recovered fault" if self.abort_reason else "second sweep"
                self._event(f"{why}: {len(left)} slots, {time_left:.0f} s left")
                sub = BeanMap([{row: ["empty"] * len(v) for row, v in tr.items()} for tr in self.round.beans.trees])
                for s in left:
                    sub.trees[s.tree][s.row][s.slot] = self.round.beans.color(s)
                level = self.obs.elevator if self.obs.elevator in ("up", "down") else "up"
                wps = plan(sub, self.field, self.rc, start_elevator=level, start_y=self.obs.pose[1])
                self.plan_wps = wps
                self.abort_reason = None
            try:
                yield from self._sweep(wps)
            except _Abort:
                pass
            yield from self._return_and_deposit()
            # Out of time, or the fault is still there after depositing: the round ends here with
            # everything scored. A fault that cleared (link back, localization re-acquired) lets
            # the robot go back for what is left.
            if self.abort_reason == "time" or (self.abort_reason and self.critical_fault()):
                break
        self.state = "DONE"
        self.detail = ""
        yield (0.0, 0.0, 0.0)

    # ------------------------------------------------------------------ status
    def score_estimate(self):
        """What the robot believes it scored (rules: pick ripe +3 / overripe +1, deposit +4)."""
        picked_r = sum(1 for p in self.picks if p["confirmed"] == "ripe")
        picked_o = sum(1 for p in self.picks if p["confirmed"] == "overripe")
        return 3 * picked_r + picked_o + 4 * (self.deposited["ripe"] + self.deposited["overripe"])

    def status(self) -> dict:
        wp = self.current_wp
        return {"state": self.state, "detail": self.detail, "elapsed": round(self.elapsed, 2),
                "paused": self.paused, "paused_s": round(self._paused_total, 2),
                "held": dict(self.held), "deposited": dict(self.deposited), "abort_reason": self.abort_reason,
                "picks": len(self.picks), "confirmed": sum(1 for p in self.picks if p["confirmed"]),
                "score_estimate": self.score_estimate(),
                "current": None if wp is None else [wp.slot.tree, wp.slot.row, wp.slot.slot],
                "plan": [[w.robot_x, w.robot_y, w.elevator, w.intake] for w in self.plan_wps],
                "events": self.events[-20:],
                "routine": None if self.routine is None else {
                    k: v for k, v in self.routine.items() if k not in ("track_heading", "max_heading_err")}}
