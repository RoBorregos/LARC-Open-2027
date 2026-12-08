"""Mission / planner / state machine node (larc_core.mission.MissionCore, the ported bean_map + planner).

Fault policy (design review): a critical fault (link, camera, localization, IMU) aborts PICKING and the
robot returns to DEPOSIT what it holds; if the fault clears it goes back for the rest. Only the
operator (WebUI stop / e-stop) parks the robot.

Manual teleop: /mission/command "manual" pre-empts the mission (the coroutine is paused and its
clock frozen) and /teleop/cmd_vel drives the robot through larc_core.teleop.ManualDrive: vx / vy
translate with a heading lock (localization yaw, or the ZED gyro before localization tracks),
wz != 0 spins freely. "auto" (or "start") hands /cmd_vel back to the mission, which resumes.

Robot tests (/mission/command "routine", args_json {"name": square | game_path | zed_cal, ...}): run by
the same coroutine machinery, see MissionCore.start_routine. The square drives on chassis-only dead
reckoning (/wheel/odom + the ZED gyro, integrated here); zed_cal reads the ZED SDK pose (/zed/pose).

Subscribes  /localization/pose, /localization/status, /robot/health, /vision/separator,
            /vision/bean_candidates, /mission/round (std_msgs/String JSON, transient local), /estop,
            /teleop/cmd_vel (geometry_msgs/Twist, body frame; used only in manual mode),
            /wheel/odom (nav_msgs/Odometry), /zed/pose (geometry_msgs/PoseStamped, zed_wrapper ~/pose)
Publishes   /cmd_vel, /actuators/cmd, /mission/state, /mission/plan (nav_msgs/Path),
            /mission/bean_map (String JSON)
Services    /mission/command (MissionCommand); client of /localization/init_control
"""
from __future__ import annotations

import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

from larc_core.localization import yaw_rate_from_imu
from larc_core.localizer import se2_compose
from larc_core.mission import MissionConfig, MissionCore, Observation, RoundInfo
from larc_core.sorting import SortingTable
from larc_core.teleop import ManualDrive, TeleopConfig
from larc_interfaces.msg import (ActuatorCommand, BeanCandidates, FieldDetection, LocalizationStatus,
                                 MissionState, RobotHealth, SeparatorReading)
from larc_interfaces.srv import InitControl, MissionCommand

from .conv import (actuators_to_msg, jdump, msg_to_candidates, pose_msg_to_zed, quat_to_yaw, stamp_to_sec,
                   yaw_to_quat)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ELEV = {"up": "up", "down": "down", "moving_up": "moving", "moving_down": "moving", "unknown": "unknown",
        "fault": "unknown", "moving": "moving"}


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission")
        p = self.declare_parameters("", [
            ("rate_hz", 50.0), ("autostart", False), ("autostart_delay_s", 2.0), ("max_time", 480.0),
            ("travel_speed", 0.35), ("near_speed", 0.15), ("second_sweep", True), ("flap_hold_m", 0.012),
            ("green_veto_m", 0.045), ("fault_grace_s", 0.5), ("link_timeout_s", 0.5), ("camera_timeout_s", 1.0),
            ("imu_timeout_s", 0.5), ("candidate_max_age_s", 0.3), ("sorting_file", ""),
            ("faults_enabled", ["link", "camera", "localization", "imu"]), ("cam_pitch_deg", 0.0),
            ("cam_yaw_deg", 180.0), ("scan_deg", 90.0), ("zed_pose_center_offset", [0.0, 0.0, 0.015]),
            ("teleop_max_lin", 0.5), ("teleop_max_spin", 2.0), ("teleop_kp", 2.5), ("teleop_ki", 2.0),
            ("teleop_kd", 0.15), ("teleop_max_corr", 0.8), ("teleop_deadman_s", 0.3)])
        g = {x.name: x.value for x in p}
        self.g = g
        sorting = SortingTable.load(g["sorting_file"]) if g["sorting_file"] else SortingTable()
        if not sorting.verified:
            self.get_logger().warn("sorting table not marked verified: run WebUI -> Component Tests -> Sorting")
        cfg = MissionConfig(max_time=g["max_time"], travel_speed=g["travel_speed"], near_speed=g["near_speed"],
                            second_sweep=g["second_sweep"], flap_hold_m=g["flap_hold_m"],
                            green_veto_m=g["green_veto_m"], fault_grace_s=g["fault_grace_s"], scan_deg=g["scan_deg"])
        self.core = MissionCore(cfg, sorting)
        self.manual_mode = False
        self.manual = ManualDrive(TeleopConfig(
            max_lin=g["teleop_max_lin"], max_spin=g["teleop_max_spin"], kp=g["teleop_kp"], ki=g["teleop_ki"],
            kd=g["teleop_kd"], max_corr=g["teleop_max_corr"], deadman_s=g["teleop_deadman_s"]))
        self.add_on_set_parameters_callback(self.on_params)
        self.round: RoundInfo | None = None
        self.pose = np.zeros(3)
        self.pose_sd = np.ones(3)
        self.loc = None
        self.health = None
        self.health_t = None
        self.det_t = None
        self.imu_t = None
        self.yaw_rate = 0.0
        self.gyro_bias = 0.0
        self.sep_colors = []
        self.cands, self.cands_t = [], None
        self.odom, self.odom_t = None, None          # chassis dead reckoning (encoders + ZED gyro)
        self.zed_pose, self.zed_t = None, None
        self.estop = False
        self.t_ready = None
        self.started = False
        self.last_cmd = None
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_act = self.create_publisher(ActuatorCommand, "/actuators/cmd", 10)
        self.pub_state = self.create_publisher(MissionState, "/mission/state", 10)
        self.pub_plan = self.create_publisher(Path, "/mission/plan", LATCHED)
        self.pub_map = self.create_publisher(String, "/mission/bean_map", LATCHED)
        self.pub_estop = self.create_publisher(Bool, "/estop", LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, "/localization/pose", self.on_pose, 10)
        self.create_subscription(LocalizationStatus, "/localization/status", self.on_loc, 10)
        self.create_subscription(RobotHealth, "/robot/health", self.on_health, 10)
        self.create_subscription(SeparatorReading, "/vision/separator", self.on_sep, 20)
        self.create_subscription(BeanCandidates, "/vision/bean_candidates", self.on_cands, 10)
        self.create_subscription(String, "/mission/round", self.on_round, LATCHED)
        self.create_subscription(Bool, "/estop", self.on_estop, LATCHED)
        self.create_subscription(FieldDetection, "/vision/detections", self.on_det, 10)
        self.create_subscription(Imu, "/imu/zed", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Twist, "/teleop/cmd_vel", self.on_teleop, 10)
        self.create_subscription(Odometry, "/wheel/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/zed/pose", self.on_zed_pose, qos_profile_sensor_data)
        self.loc_cli = self.create_client(InitControl, "/localization/init_control")
        self.create_service(MissionCommand, "/mission/command", self.on_command)
        self.create_timer(1.0 / g["rate_hz"], self.tick)
        self.create_timer(0.5, self.publish_map)
        self._plan_len = -1

    # ------------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, m):
        q = m.pose.pose
        self.pose = np.array([q.position.x, q.position.y, quat_to_yaw(q.orientation)])
        c = np.array(m.pose.covariance).reshape(6, 6)
        self.pose_sd = np.sqrt(np.maximum([c[0, 0], c[1, 1], c[5, 5]], 0.0))

    def on_loc(self, m):
        self.loc = m
        try:
            self.gyro_bias = math.radians(float(json.loads(m.detail_json).get("gyro_bias_dps", 0.0)))
        except (ValueError, TypeError):
            pass

    def on_health(self, m):
        self.health, self.health_t = m, self.now()

    def on_det(self, m):
        self.det_t = self.now()

    def on_imu(self, m):
        self.imu_t = self.now()
        w = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        self.yaw_rate = yaw_rate_from_imu(w, self.g["cam_pitch_deg"], self.g["cam_yaw_deg"])

    def on_odom(self, m):
        """Wheel encoders (body velocity) + the bias-corrected ZED gyro -> chassis-only pose."""
        t = stamp_to_sec(m.header.stamp)
        if self.odom is None:
            self.odom, self.odom_t = np.zeros(3), t
            return
        dt = min(max(t - self.odom_t, 0.0), 0.1)
        self.odom_t = t
        v = m.twist.twist.linear
        wz = (self.yaw_rate - self.gyro_bias) if self.imu_t is not None else m.twist.twist.angular.z
        self.odom = se2_compose(self.odom, np.array([v.x * dt, v.y * dt, wz * dt]))

    def on_zed_pose(self, m):
        self.zed_pose = pose_msg_to_zed(m.pose, self.g["zed_pose_center_offset"])
        self.zed_t = stamp_to_sec(m.header.stamp)

    def on_sep(self, m):
        self.sep_colors.append(m.color)

    def on_cands(self, m):
        self.cands, self.cands_t = msg_to_candidates(m), self.now()

    def on_round(self, m):
        try:
            self.round = RoundInfo.from_dict(json.loads(m.data))
            self.get_logger().info(f"round received: boxes {self.round.box_sectors} pools {self.round.pools}")
            self.publish_map()
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f"bad round json: {e}")

    def on_estop(self, m):
        self.estop = bool(m.data)
        self.core.estop = self.estop
        if self.estop:
            self.manual.reset()

    # teleop_* (WebUI "PID & tunables") apply live; the rest need a restart
    TELEOP_LIVE = {"teleop_max_lin": "max_lin", "teleop_max_spin": "max_spin", "teleop_kp": "kp", "teleop_ki": "ki",
                   "teleop_kd": "kd", "teleop_max_corr": "max_corr", "teleop_deadman_s": "deadman_s"}

    def on_params(self, params):
        cfg = self.manual.teleop.cfg
        for p in params:
            if p.name in self.TELEOP_LIVE:
                v = float(p.value)
                if not math.isfinite(v) or v < 0.0:
                    return SetParametersResult(successful=False, reason=f"{p.name} must be a finite value >= 0")
        for p in params:
            if p.name in self.TELEOP_LIVE:
                setattr(cfg, self.TELEOP_LIVE[p.name], float(p.value))
                self.g[p.name] = float(p.value)
        live = [p.name for p in params if p.name in self.TELEOP_LIVE]
        return SetParametersResult(successful=True, reason="applied" if live else "stored; applies on restart")

    def on_teleop(self, m):
        # deadman on the wall clock: the browser re-sends every 100 ms (independent of sim time)
        self.manual.set_input(time.monotonic(), m.linear.x, m.linear.y, m.angular.z)

    def set_manual(self, on: bool):
        if on == self.manual_mode:
            return
        self.manual_mode = self.core.paused = on
        self.manual.reset()
        if not on:
            self.pub_cmd.publish(Twist())       # whatever the keys last commanded, stop before handing back
        self.get_logger().info("manual teleop: mission paused" if on else "autonomous: mission resumed")

    def on_command(self, req, res):
        c = req.command
        if c == "start":
            if req.round_json:
                try:
                    self.round = RoundInfo.from_dict(json.loads(req.round_json))
                except Exception as e:      # noqa: BLE001
                    res.ok, res.message = False, f"bad round_json: {e}"
                    return res
            if self.round is None:
                res.ok, res.message = False, "no round info (publish /mission/round or pass round_json)"
                return res
            self.set_manual(False)
            self.core.start(self.round, self.now())
            self.started = True
            res.ok, res.message = True, "mission started"
        elif c == "routine":
            try:
                args = json.loads(req.args_json or "{}")
                name = str(args.pop("name", ""))
                rnd = self.round
                if req.round_json:
                    rnd = RoundInfo.from_dict(json.loads(req.round_json))
                if self.core._gen is not None:
                    raise ValueError("the mission or a test is running: stop it first")
                if self.estop:
                    raise ValueError("release the e-stop first")
                self.set_manual(False)
                self.core.start_routine(name, self.now(), args, rnd)
                self.started = True
                res.ok, res.message = True, f"test {name} started"
            except (ValueError, KeyError, TypeError) as e:
                res.ok, res.message = False, str(e)
        elif c == "stop":
            self.core.stop()
            res.ok, res.message = True, "stopped"
        elif c == "reset":
            self.core.reset()
            self.started = False
            res.ok, res.message = True, "reset"
        elif c in ("manual", "auto"):
            self.set_manual(c == "manual")
            running = self.core._gen is not None
            res.ok = True
            res.message = (("manual teleop" + (" (mission paused)" if running else "")) if c == "manual" else
                           ("autonomous" + (" (mission resumed)" if running else "")))
        elif c in ("estop", "release"):
            self.pub_estop.publish(Bool(data=(c == "estop")))
            self.on_estop(Bool(data=(c == "estop")))
            res.ok, res.message = True, c
        else:
            res.ok, res.message = False, f"unknown command {c}"
        return res

    # ------------------------------------------------------------------ loop
    def faults(self, t):
        f = set()
        en = set(self.g["faults_enabled"])
        if "link" in en and (self.health_t is None or t - self.health_t > self.g["link_timeout_s"] or
                             not self.health.link_up):
            f.add("link")
        tracking = self.loc is not None and self.loc.state == "tracking"
        if "camera" in en and tracking and (self.det_t is None or t - self.det_t > self.g["camera_timeout_s"]):
            f.add("camera")
        if "imu" in en and (self.imu_t is None or t - self.imu_t > self.g["imu_timeout_s"]):
            f.add("imu")
        return f

    def tick(self):
        t = self.now()
        if self.g["autostart"] and not self.started and self.round is not None and self.health is not None:
            if self.t_ready is None:
                self.t_ready = t
            elif t - self.t_ready >= self.g["autostart_delay_s"]:
                self.core.start(self.round, t)
                self.started = True
                self.get_logger().info("autostart: mission started")
        loc = self.loc
        cands = self.cands if self.cands_t is not None and t - self.cands_t < self.g["candidate_max_age_s"] else []
        obs = Observation(t=t, pose=self.pose.copy(), pose_sd=self.pose_sd.copy(),
                          yaw_rate=self.yaw_rate - self.gyro_bias,
                          loc_state=loc.state if loc else "idle", loc_shots=int(loc.shots) if loc else 0,
                          loc_ambiguous=bool(loc.ambiguous) if loc else False,
                          elevator=ELEV.get(self.health.elevator, "unknown") if self.health else "unknown",
                          separator_colors=self.sep_colors, bean_candidates=cands, faults=self.faults(t),
                          odom=None if self.odom is None else self.odom.copy(),
                          zed_pose=self.zed_pose, zed_t=self.zed_t)
        self.sep_colors = []
        cmd = self.core.step(obs)
        for r in cmd.loc_requests:
            if self.loc_cli.service_is_ready():
                self.loc_cli.call_async(InitControl.Request(action=r))
            else:
                self.get_logger().warn(f"localization service not ready, dropped {r}")
        running = self.core._gen is not None
        a = actuators_to_msg(ActuatorCommand(), cmd)
        a.header.stamp = self.get_clock().now().to_msg()
        # Manual mode owns /cmd_vel (teleop with heading lock). Otherwise only a running mission owns
        # /cmd_vel and /actuators/cmd: when idle / stopped / done the WebUI component tests (omni jog,
        # servo sliders) drive the robot instead. Actuators keep the mission's state while paused.
        if self.manual_mode:
            v = self.manual.command(obs, time.monotonic())
            if self.estop:
                v = (0.0, 0.0, 0.0)
            tw = Twist()
            tw.linear.x, tw.linear.y, tw.angular.z = (float(x) for x in v)
            self.pub_cmd.publish(tw)
        elif running or self.estop:
            tw = Twist()
            if not self.estop:
                tw.linear.x, tw.linear.y, tw.angular.z = float(cmd.vx), float(cmd.vy), float(cmd.wz)
            self.pub_cmd.publish(tw)
        if running:
            self.pub_act.publish(a)
        self.last_cmd = cmd
        st = self.core.status()
        m = MissionState()
        m.header.stamp = a.header.stamp
        m.state, m.detail, m.elapsed = st["state"], st["detail"], float(st["elapsed"])
        m.abort_reason = st["abort_reason"] or ""
        m.score_estimate = int(st["score_estimate"])
        m.held_ripe, m.held_overripe = int(st["held"]["ripe"]), int(st["held"]["overripe"])
        m.deposited_ripe, m.deposited_overripe = int(st["deposited"]["ripe"]), int(st["deposited"]["overripe"])
        st["faults"] = sorted(obs.faults)
        st["critical_fault"] = self.core.critical_fault()
        st["control"] = {"mode": "manual" if self.manual_mode else "auto", **self.manual.status()}
        m.status_json = jdump(st)
        self.pub_state.publish(m)
        if len(self.core.plan_wps) != self._plan_len:
            self._plan_len = len(self.core.plan_wps)
            self.publish_plan()

    def publish_plan(self):
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for w in self.core.plan_wps:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(w.robot_x), float(w.robot_y)
            ps.pose.position.z = 1.0 if w.elevator == "up" else 0.0
            ps.pose.orientation = yaw_to_quat(0.0)
            path.poses.append(ps)
        self.pub_plan.publish(path)

    def publish_map(self):
        if self.round is None:
            return
        picks = [{"slot": p["slot"], "class": p["class"], "confirmed": p["confirmed"], "veto": p["veto"]}
                 for p in self.core.picks]
        self.pub_map.publish(String(data=jdump({"round": self.round.to_dict(), "picks": picks,
                                                "sorting": self.core.sort.chain()})))


def main(args=None):
    rclpy.init(args=args)
    n = MissionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
