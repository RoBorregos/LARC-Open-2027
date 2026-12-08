"""SimWorld: one simulated LARC OPEN round with the full 3D robot.

It holds the truth (SimRobot motion + error model from the validated study), the MuJoCo
scene, and the robot's mechanisms (elevator, intake flaps, separator gate, deposit doors).
It produces the same sensor data the real robot produces, and it judges the round with
the rulebook's scoring:

  sensors  : wheel odometry, ZED IMU (gyro in the tilted IMU frame + fused orientation),
             BNO085 heading, 4 ToFs (ray cast, robot geoms excluded), IR, ZED left/right
             images, separator C920 image, rear benefits C920 image, elevator limit state
  actuators: body velocity, elevator target, intake flaps, separator side, doors
  truth    : pose, picks (judged physically at the intake mouth on the flap's rising edge),
             separator compartments, deposits (door open while the rear is at a box),
             violations, final score per bean state

The headless pipeline (pipeline.py) and the ROS 2 MuJoCo bridge (larc_sim) both drive
this class, so the ROS topics carry exactly what the validated sim used.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional

import cv2
import mujoco
import numpy as np

from .bean_map import COLOR_CLASS, Slot
from .field_geometry import (BEAN_DIAMETER, FIELD_X, FIELD_Y, ROW_SLOTS, ROWS, TAPE, slot_position)
from .localization import R_to_quat, euler_zyx_to_R, imu_mount_R
from .localizer import se2_compose, wrap
from .robot_model import ELEVATOR_STROKE, LOWER_MOUTH_Z, ROBOT_GEOM_GROUP, TOFS, ZED
from .scene import COLOR_RGBA, bean_geom_name, build_mjcf, euler_to_quat
from .sim_robot import ErrorModel, SimRobot
from .vision import zed_camera
from .world import (SIM_FIELD, box_rect, draw_round, pool_rect, tree_base_rect)

ROBOT_HALF = 0.20
WHEELS_XY = [(0.15, 0.19), (0.15, -0.19), (-0.15, 0.19), (-0.15, -0.19)]
INTAKE_X = 0.21
RESOLUTIONS = {"vga": (672, 376), "hd720": (1280, 720)}

# Physical servo angles for the visuals (ServoConfig.h), rad relative to home.
FLAP_OUT = math.radians(39)
SEP_SIDE = {"neutral": 0.0, "left": math.radians(-44), "right": math.radians(47)}
DOOR_OPEN = math.radians(87)


def _rect_corners(pose, hx, hy):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    pts = np.array([[hx, hy], [hx, -hy], [-hx, -hy], [-hx, hy]])
    return pose[:2] + pts @ np.array([[c, s], [-s, c]])


def _overlap_obb_aabb(corners, rect):
    x0, x1, y0, y1 = rect
    box = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    e1, e2 = corners[1] - corners[0], corners[3] - corners[0]
    for axis in (np.array([1.0, 0]), np.array([0, 1.0]), e1, e2):
        a = corners @ axis
        b = box @ axis
        if a.max() < b.min() or b.max() < a.min():
            return False
    return True


@dataclass
class SimConfig:
    seed: int = 0
    dt: float = 0.01
    res: str = "vga"
    # ZED 2 centre (between the lenses) in base_link: the rear mount, level, looking backwards
    cam_pitch_deg: float = ZED["pitch_deg"]
    cam_height: float = ZED["z"]
    cam_x: float = ZED["x"]
    cam_y: float = ZED["y"]
    cam_yaw_deg: float = ZED["yaw_deg"]  # 180 = the ZED looks backwards
    robot: str = "full"                  # "full" 3D robot | "box" validated placeholder
    extrinsic_error: bool = True         # the real ZED sits slightly off its nominal pose
    em: ErrorModel = field(default_factory=ErrorModel)
    elevator_move_s: float = 9.0         # open loop, StateMachineConfig.h kElevatorUpMs
    start_elevator: float = 0.0          # 0 = down (robot starts folded), 1 = up
    pick_lat_ok: float = 0.020           # MEASURE: intake capture window (half width)
    pick_depth_ok: float = 0.020
    knock_lat: float = 0.046             # 0.12 pitch - 0.074: the intake touches a bean this close
    sep_transit_s: float = 0.30          # intake -> separator camera view
    sep_view_s: float = 0.50             # bean visible to the separator camera
    sep_drop_s: float = 0.40             # after entering the view the gate decides the compartment
    # Physical wiring truth: which door empties which compartment. The robot's belief is
    # SortingTable.side_door; a mismatch here is what the WebUI sorting self-test catches.
    door_truth: dict = field(default_factory=lambda: {"left": "benefit2", "right": "benefit1"})
    deposit_gap: tuple = (0.0, 0.08)
    deposit_lat: float = 0.12
    max_time: float = 480.0
    render: bool = True
    link_drop: Optional[tuple] = None    # (t0, t1): simulate a Teensy link loss window


class SimWorld:
    def __init__(self, cfg: SimConfig | None = None, mesh_dir=None):
        self.cfg = cfg = cfg or SimConfig()
        self.rnd = draw_round(cfg.seed)
        W, H = RESOLUTIONS[cfg.res]
        self.cam = zed_camera(cfg.cam_x, cfg.cam_y, cfg.cam_height, cfg.cam_pitch_deg, cfg.cam_yaw_deg,
                              width=W, height=H)
        self.model = mujoco.MjModel.from_xml_string(build_mjcf(self.rnd, self.cam, robot=cfg.robot,
                                                               mesh_dir=mesh_dir))
        self.data = mujoco.MjData(self.model)
        self.robot_body = self.model.body("robot").id
        self.mocap = self.model.body_mocapid[self.robot_body]
        self.rng = np.random.default_rng(cfg.seed + 1000)
        em = cfg.em
        self.truth = SimRobot(self.rnd.start_pose, em, self.rng)
        # Truth extrinsics differ from the nominal ones the robot uses (calibration residual).
        self.extr_err = (np.array([self.rng.normal(0, em.cam_pitch_err_sd), self.rng.normal(0, em.cam_yaw_err_sd),
                                   self.rng.normal(0, em.cam_height_err_sd)]) if cfg.extrinsic_error else np.zeros(3))
        self._apply_extrinsics()
        self.scene_opt = mujoco.MjvOption()
        self.scene_opt.geomgroup[:] = 1                  # robot geoms live in group 3 (hidden by default)
        self.ray_groups = np.ones(6, np.uint8)
        self.ray_groups[ROBOT_GEOM_GROUP] = 0
        self._renderers = {}
        self._jq = {}
        for jn in ("elevator_joint", "intake_lower_flap_joint", "intake_upper_flap_joint", "separator_joint",
                   "door_benefit1_joint", "door_benefit2_joint"):
            try:
                self._jq[jn] = self.model.joint(jn).qposadr[0]
            except KeyError:
                pass
        self.wheel_q = {}
        for wn in ("wheel_ul", "wheel_ur", "wheel_ll", "wheel_lr"):
            try:
                self.wheel_q[wn] = self.model.joint(f"{wn}_joint").qposadr[0]
            except KeyError:
                pass
        self.t = 0.0
        self.cmd_v, self.cmd_w = np.zeros(2), 0.0
        # mechanisms
        self.elev_pos = float(cfg.start_elevator)        # 0 down .. 1 up
        self.elev_target = None
        self.flaps = {"lower": False, "upper": False}
        self.separator = "neutral"
        self.doors = {"benefit1": False, "benefit2": False}
        self.estop = False
        # bean bookkeeping: state per slot: "tree" | "robot:<where>" | "box:<color>" | "field" | "lost"
        self.bean_state = {}
        for t in range(3):
            for row in ROWS:
                for i in range(ROW_SLOTS[row]):
                    c = self.rnd.beans.trees[t][row][i]
                    if c != "empty":
                        self.bean_state[(t, row, i)] = "tree"
        self.in_transit = []           # [(slot, t_captured)]
        self.compartments = {"left": [], "right": [], "neutral": []}
        self.picks, self.deposits, self.events = [], [], []
        self.violations = {"perimeter": 0, "pool": 0, "tree": 0, "box_push": 0, "two_beans": 0}
        self._in_violation = set()
        self.wheel_angle = np.zeros(4)
        self.zed_yaw_drift = 0.0
        self._sync_scene()

    # ------------------------------------------------------------------ scene
    def _apply_extrinsics(self):
        pe, ye, he = self.extr_err
        R = self.cam.R_robot_cam(-pe, -ye)
        q = R_to_quat(R)                                  # x y z w
        a = math.radians(self.cam.yaw_deg)
        right = (self.cam.x + math.sin(a) * self.cam.baseline, self.cam.y - math.cos(a) * self.cam.baseline)
        for name, (x, y) in (("zed_left", (self.cam.x, self.cam.y)), ("zed_right", right)):
            cid = self.model.camera(name).id
            self.model.cam_quat[cid] = [q[3], q[0], q[1], q[2]]
            self.model.cam_pos[cid] = [x, y, self.cam.z - he]

    def _sync_scene(self):
        tr = self.truth
        self.data.mocap_pos[self.mocap] = [tr.x, tr.y, 0.0]
        self.data.mocap_quat[self.mocap] = euler_to_quat(tr.th, tr.pitch, tr.roll)
        q = self.data.qpos
        if "elevator_joint" in self._jq:
            q[self._jq["elevator_joint"]] = self.elev_pos * ELEVATOR_STROKE
        for k in ("lower", "upper"):
            jn = f"intake_{k}_flap_joint"
            if jn in self._jq:
                q[self._jq[jn]] = FLAP_OUT if self.flaps[k] else 0.0
        if "separator_joint" in self._jq:
            q[self._jq["separator_joint"]] = SEP_SIDE.get(self.separator, 0.0)
        for d in ("benefit1", "benefit2"):
            jn = f"door_{d}_joint"
            if jn in self._jq:
                q[self._jq[jn]] = (-DOOR_OPEN if d == "benefit2" else DOOR_OPEN) if self.doors[d] else 0.0
        for i, (wn, adr) in enumerate(self.wheel_q.items()):
            q[adr] = self.wheel_angle[i]
        for i in range(8):
            body = self.model.body(f"spect{i}").id
            mid = self.model.body_mocapid[body]
            ph = self.t * 0.3 + i
            if i < 4:
                self.data.mocap_pos[mid] = [3.5 + 0.2 * math.sin(ph), 0.4 + 0.9 * i + 0.4 * math.sin(ph * 0.7), 0]
            else:
                self.data.mocap_pos[mid] = [0.3 + 0.8 * (i - 4) + 0.4 * math.sin(ph), 4.1 + 0.2 * math.cos(ph), 0]
        mujoco.mj_forward(self.model, self.data)

    def renderer(self, w, h):
        key = (w, h)
        if key not in self._renderers:
            self._renderers[key] = mujoco.Renderer(self.model, h, w)
        return self._renderers[key]

    def render(self, camera: str, w: int, h: int) -> np.ndarray:
        self._sync_scene()
        r = self.renderer(w, h)
        r.update_scene(self.data, camera=camera, scene_option=self.scene_opt)
        return r.render()

    def render_zed(self, eye="left"):
        return self.render(f"zed_{eye}", self.cam.width, self.cam.height)

    def render_benefits(self, w=320, h=240):
        return self.render("cam_benefits", w, h)

    def close(self):
        for r in self._renderers.values():
            r.close()
        self._renderers = {}

    def _hide_bean(self, slot):
        gid = self.model.geom(bean_geom_name(*slot)).id
        self.model.geom_rgba[gid, 3] = 0.0

    # ------------------------------------------------------------------ actuators
    def link_ok(self):
        ld = self.cfg.link_drop
        return not (ld and ld[0] <= self.t < ld[1])

    def command(self, vx=0.0, vy=0.0, wz=0.0, elevator=None, intake_lower=None, intake_upper=None,
                separator=None, doors=None):
        """Apply actuator commands. While the (simulated) Teensy link is down the firmware is
        in safe stop: motors off, actuators hold."""
        if not self.link_ok() or self.estop:
            self.cmd_v, self.cmd_w = np.zeros(2), 0.0
            return
        self.cmd_v, self.cmd_w = np.array([vx, vy], float), float(wz)
        if elevator in ("up", "down"):
            self.elev_target = 1.0 if elevator == "up" else 0.0
        for k, v in (("lower", intake_lower), ("upper", intake_upper)):
            if v is not None:
                if v and not self.flaps[k]:
                    self._flap_rising(k)
                self.flaps[k] = bool(v)
        if separator is not None:
            self.separator = separator
        if doors is not None:
            for d, v in doors.items():
                if v and not self.doors[d]:
                    self._door_rising(d)
                self.doors[d] = bool(v)

    # ------------------------------------------------------------------ physics tick
    def step(self, dt: Optional[float] = None):
        dt = dt or self.cfg.dt
        tr = self.truth
        tr.step(dt, self.cmd_v, self.cmd_w)
        self.t += dt
        if self.elev_target is not None:
            rate = dt / self.cfg.elevator_move_s
            self.elev_pos += float(np.clip(self.elev_target - self.elev_pos, -rate, rate))
        # wheel spin for the visuals (X-drive inverse kinematics)
        vx, vy, w = tr.v[0], tr.v[1], tr.w
        for i, ang in enumerate((135, 45, -135, -45)):
            a = math.radians(ang)
            self.wheel_angle[i] += dt * (-math.sin(a) * vx + math.cos(a) * vy + 0.212 * w) / 0.048
        self.zed_yaw_drift += self.rng.normal(0, math.radians(0.01) * math.sqrt(dt))
        self._separator_tick()
        self._check_violations()

    # ------------------------------------------------------------------ sensors
    def odometry(self, dt=None):
        """Body-frame displacement the encoders report (exactly zero when the wheels are still)."""
        dt = dt or self.cfg.dt
        if np.linalg.norm(self.truth.v) < 1e-4 and abs(self.truth.w) < 1e-4:
            return 0.0, 0.0
        return self.truth.odometry(dt)

    def wheels_still(self):
        return np.linalg.norm(self.truth.v) < 1e-4 and abs(self.truth.w) < 1e-4

    def gyro_z(self):
        """Yaw rate the ZED IMU reports, expressed in base_link (bias + noise)."""
        return self.truth.gyro()

    def imu_tilt(self):
        """(pitch, roll) of the chassis from the ZED IMU (bias + noise), rad."""
        return self.truth.imu_tilt()

    def zed_imu(self):
        """ZED 2 IMU message content: (orientation xyzw of imu_link in a gravity-aligned frame,
        angular velocity in imu_link rad/s, linear acceleration in imu_link m/s^2)."""
        tr = self.truth
        pitch, roll = tr.imu_tilt()
        R_wb = euler_zyx_to_R(tr.th + self.zed_yaw_drift, pitch, roll)
        Rm = imu_mount_R(self.cfg.cam_pitch_deg, self.cfg.cam_yaw_deg)
        R_wi = R_wb @ Rm
        w_body = np.array([0.0, 0.0, self.truth.gyro()])
        w_imu = Rm.T @ w_body
        g_imu = R_wi.T @ np.array([0, 0, 9.81])
        a_body = np.array([tr.acc[0], tr.acc[1], 0.0])
        return R_to_quat(R_wi), w_imu, g_imu + Rm.T @ a_body

    # ZED SDK world frame: gravity aligned, floor at z = 0, arbitrary origin / heading (where tracking
    # started), so nothing downstream may assume it matches the field frame.
    ZED_WORLD = (0.37, -1.2, 0.9)

    def zed_sdk_pose(self):
        """ZED SDK positional tracking of the camera CENTRE (floor-aligned): (x, y, z, yaw, pitch, roll),
        the truth mount (nominal + extrinsic error) seen from a world frame with its own origin."""
        tr, cfg, em = self.truth, self.cfg, self.cfg.em
        pe, ye, he = self.extr_err
        ym = math.radians(cfg.cam_yaw_deg) - ye
        c, s = math.cos(tr.th), math.sin(tr.th)
        fx = tr.x + c * cfg.cam_x - s * cfg.cam_y
        fy = tr.y + s * cfg.cam_x + c * cfg.cam_y
        wx, wy, wth = self.ZED_WORLD
        cw, sw = math.cos(wth), math.sin(wth)
        n = self.rng.normal(0, em.zed_track_noise, 3)
        x = wx + cw * fx - sw * fy + n[0]
        y = wy + sw * fx + cw * fy + n[1]
        z = cfg.cam_height - he + n[2]
        yaw = wrap(wth + tr.th + ym + self.zed_yaw_drift + self.rng.normal(0, math.radians(0.03)))
        pitch = math.radians(cfg.cam_pitch_deg) - pe + math.cos(ym) * tr.pitch + math.sin(ym) * tr.roll
        roll = math.cos(ym) * tr.roll - math.sin(ym) * tr.pitch
        return np.array([x, y, z, yaw, pitch, roll])

    def bno_yaw(self):
        """BNO085 game rotation vector yaw (slow drift, 0.5 deg noise)."""
        return self.truth.th + 0.5 * self.zed_yaw_drift + self.rng.normal(0, math.radians(0.5))

    def tof(self):
        """All four ToFs, metres (None = no target / out of range)."""
        self._sync_scene()
        return self.truth.tof(self.model, self.data, self.robot_body, geomgroup=self.ray_groups)

    def ir(self):
        """D-SUN IR obstacle sensors (FL, FR, BL, BR): True = obstacle within ~8 cm."""
        r = self.tof()
        return {k: (v is not None and v < 0.08) for k, v in r.items()}

    def elevator_state(self):
        if self.elev_pos >= 1.0 - 1e-6:
            return "up"
        if self.elev_pos <= 1e-6:
            return "down"
        return "moving"

    def limit_switches(self):
        """pins.h kLimitSwitchPin (7) = top, kLimitSwitch2Pin (6) = bottom."""
        return {"top": self.elev_pos >= 1.0 - 1e-6, "bottom": self.elev_pos <= 1e-6}

    # ------------------------------------------------------------------ intake / beans
    def _mouths(self):
        """Truth (x, y, z) of both intake mouths in the field frame."""
        p = se2_compose(self.truth.pose, np.array([INTAKE_X, 0.0, 0.0]))
        zl = LOWER_MOUTH_Z + ELEVATOR_STROKE * self.elev_pos
        return {"lower": (p[0], p[1], zl), "upper": (p[0], p[1], zl + ELEVATOR_STROKE)}

    def _beans_near(self, intake, lat=0.15, dz=0.03):
        mx, my, mz = self._mouths()[intake]
        out = []
        for (t, row, i), st in self.bean_state.items():
            if st != "tree":
                continue
            bx, by, bz = slot_position(t, row, i, SIM_FIELD)
            if abs(bz - mz) > dz or abs(by - my) > lat or abs(bx - mx) > 0.08:
                continue
            out.append(((t, row, i), by - my, bx - mx))
        return out

    def bean_candidates(self, noise=0.003):
        """Close-range intake view: every bean the intake could reach, both intakes (what the
        real robot gets from the bean pre-scan / intake camera hook)."""
        out = []
        if self.elevator_state() == "moving":
            return out
        for intake in ("lower", "upper"):
            for slot, dy, dx in self._beans_near(intake):
                c = self.rnd.beans.trees[slot[0]][slot[1]][slot[2]]
                out.append({"intake": intake, "color": c, "dy": dy + self.rng.normal(0, noise),
                            "dx": dx + self.rng.normal(0, noise), "slot": list(slot)})
        return out

    def _flap_rising(self, intake):
        if self.elevator_state() == "moving":
            self.picks.append({"t": round(self.t, 2), "intake": intake, "outcome": "elevator_moving"})
            return
        near = sorted(self._beans_near(intake, lat=self.cfg.knock_lat), key=lambda b: abs(b[1]))
        rec = {"t": round(self.t, 2), "intake": intake, "outcome": "empty", "slot": None}
        knocked = 0
        for slot, dy, dx in near:
            if abs(dy) <= self.cfg.pick_lat_ok and abs(dx) <= self.cfg.pick_depth_ok and rec["slot"] is None:
                rec.update(outcome="ok", slot=list(slot), e_lat=dy, e_depth=dx,
                           color=self.rnd.beans.trees[slot[0]][slot[1]][slot[2]])
                self.bean_state[slot] = "robot:transit"
                self.in_transit.append((slot, self.t))
                self._hide_bean(slot)
            elif abs(dx) <= 0.03:
                # touched but not captured: knocked off the holder onto the field
                self.bean_state[slot] = "field"
                self._hide_bean(slot)
                knocked += 1
                rec.setdefault("knocked", []).append(list(slot))
                if rec["outcome"] == "empty":
                    rec.update(outcome="miss_knocked", e_lat=dy, e_depth=dx)
        if knocked + (rec["outcome"] == "ok") >= 2:
            self.violations["two_beans"] += 1
            self.events.append((round(self.t, 2), "VIOLATION two beans moved at once (restart)"))
        self.picks.append(rec)

    def _separator_tick(self):
        cfg = self.cfg
        keep = []
        for slot, t0 in self.in_transit:
            if self.t - t0 >= cfg.sep_transit_s + cfg.sep_drop_s:
                side = self.separator if self.separator in ("left", "right") else "neutral"
                self.compartments[side].append(slot)
                self.bean_state[slot] = f"robot:{side}"
            else:
                keep.append((slot, t0))
        self.in_transit = keep

    def separator_bean(self):
        """Colour of the bean in the separator camera view right now, or None."""
        cfg = self.cfg
        for slot, t0 in self.in_transit:
            if cfg.sep_transit_s <= self.t - t0 <= cfg.sep_transit_s + cfg.sep_view_s:
                return self.rnd.beans.trees[slot[0]][slot[1]][slot[2]]
        return None

    def render_separator(self, w=320, h=240):
        """Synthetic separator C920 frame: chute background + the bean when present."""
        img = np.full((h, w, 3), (205, 200, 190), np.uint8)
        cv2.rectangle(img, (0, int(0.8 * h)), (w, h), (120, 110, 100), -1)
        col = self.separator_bean()
        if col is not None:
            rgba = [float(x) for x in COLOR_RGBA[col].split()]
            rgb = tuple(int(255 * c) for c in rgba[:3])
            cv2.circle(img, (w // 2, h // 2), int(0.22 * h), rgb, -1, cv2.LINE_AA)
            cv2.circle(img, (w // 2 - int(0.07 * h), h // 2 - int(0.07 * h)), int(0.05 * h),
                       tuple(min(255, c + 70) for c in rgb), -1, cv2.LINE_AA)
        n = self.rng.normal(0, 2.0, img.shape)
        return np.clip(img + n, 0, 255).astype(np.uint8)

    # ------------------------------------------------------------------ doors / deposits
    def _box_at_rear(self):
        pose = self.truth.pose
        rear = se2_compose(pose, np.array([-ROBOT_HALF, 0.0, 0.0]))
        for color, sec in self.rnd.box_sectors.items():
            bx0, bx1, by0, by1 = box_rect(sec)
            gap, lat = rear[0] - bx1, rear[1] - (by0 + by1) / 2
            if (self.cfg.deposit_gap[0] <= gap <= self.cfg.deposit_gap[1] and abs(lat) <= self.cfg.deposit_lat
                    and abs(pose[2]) < math.radians(12)):
                return color, gap, lat
        return None, None, None

    def _door_rising(self, door):
        sides = [s for s, d in self.cfg.door_truth.items() if d == door]
        beans = [b for s in sides for b in self.compartments[s]]
        for s in sides:
            self.compartments[s] = []
        color, gap, lat = self._box_at_rear()
        for b in beans:
            self.bean_state[b] = f"box:{color}" if color else "field"
        self.deposits.append({"t": round(self.t, 2), "door": door, "box": color, "beans": [list(b) for b in beans],
                              "gap": gap, "lat": lat})
        self.events.append((round(self.t, 2), f"door {door} opened at box {color}: {len(beans)} beans"))

    # ------------------------------------------------------------------ rules
    def _check_violations(self):
        pose = self.truth.pose
        c, s = math.cos(pose[2]), math.sin(pose[2])
        now = set()
        for wx, wy in WHEELS_XY:
            px, py = pose[0] + c * wx - s * wy, pose[1] + s * wx + c * wy
            r = 0.015
            if px - r < TAPE or px + r > FIELD_X - TAPE or py - r < TAPE or py + r > FIELD_Y - TAPE:
                now.add("perimeter")
        corners = _rect_corners(pose, ROBOT_HALF, ROBOT_HALF)
        for k in self.rnd.pools:
            if _overlap_obb_aabb(corners, pool_rect(k)):
                now.add("pool")
        for t in range(3):
            if _overlap_obb_aabb(corners, tree_base_rect(t)):
                now.add("tree")
        for color, sec in self.rnd.box_sectors.items():
            if _overlap_obb_aabb(corners, box_rect(sec)):
                now.add("box_push")
        for v in now - self._in_violation:
            self.violations[v] += 1
            self.events.append((round(self.t, 2), f"VIOLATION {v}"))
        self._in_violation = now

    def score(self) -> dict:
        """Rulebook section 7 scoring of the bean states right now (end of round)."""
        pts, tally = 0, {}
        for slot, st in self.bean_state.items():
            if st == "tree":
                continue
            cls = COLOR_CLASS[self.rnd.beans.trees[slot[0]][slot[1]][slot[2]]]
            if cls == "green":
                key, p = "green_off_tree", -7
            elif st.startswith("robot"):
                key, p = f"{cls}_in_robot", 3 if cls == "ripe" else 1
            elif st.startswith("box:"):
                box = st[4:]
                right = (box == "red") == (cls == "ripe")
                key = f"{cls}_{'correct' if right else 'wrong'}_box"
                p = (7 if cls == "ripe" else 5) if right else (-7 if cls == "ripe" else -5)
            else:
                key, p = "abandoned", -7
            tally[key] = tally.get(key, 0) + 1
            pts += p
        restarts = self.violations["perimeter"] + self.violations["pool"] + self.violations["two_beans"]
        return {"points": pts, "tally": tally, "restart_events": restarts}

    # ------------------------------------------------------------------ round info
    def round_info(self) -> dict:
        """What the team enters before the round (bean map, pools, box sectors)."""
        return {"seed": self.rnd.seed, "beans": {"trees": self.rnd.beans.trees}, "pools": list(self.rnd.pools),
                "box_sectors": dict(self.rnd.box_sectors), "start_sector": self.rnd.start_sector}

    def ground_truth(self) -> dict:
        return {"t": self.t, "pose": self.truth.pose.tolist(), "pitch": self.truth.pitch, "roll": self.truth.roll,
                "elevator": self.elev_pos, "violations": dict(self.violations), "score": self.score()}
