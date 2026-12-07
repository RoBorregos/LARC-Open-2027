"""MuJoCo sim bridge: the same topics as teensy_bridge + the cameras, so every other node runs
unchanged against the simulator (use_sim_time: true; this node publishes /clock).

Publishes  /clock, /wheel/odom, /imu/zed (sensor_msgs/Imu, imu frame), /imu/bno085, /tof/ranges, /ir/state,
           /zed/pose (PoseStamped: ZED SDK positional tracking of the camera centre, floor aligned),
           /robot/health, /zed/left/image_raw, /camera/separator/image_raw, /camera/benefits/image_raw,
           /vision/bean_candidates (truth-based stand-in for the intake pre-scan hook),
           /sim/ground_truth (PoseStamped), /sim/status (String JSON: score, violations, picks),
           /sim/round and /mission/round (String JSON, transient local)
Subscribes /cmd_vel, /actuators/cmd, /estop
Services   /teensy/test (subset: elevator, servo_pose, enc_zero, estop) so the WebUI works in sim

Headless rendering: MUJOCO_GL=egl (GPU) or osmesa (CPU, slow: lower zed_hz / real_time_factor).
"""
from __future__ import annotations

import json
import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool, String

from larc_core import kinematics as K
from larc_core.sim_world import SimConfig, SimWorld
from larc_interfaces.msg import (ActuatorCommand, BeanCandidate, BeanCandidates, IRState, RobotHealth, ToFRanges)
from larc_interfaces.srv import TeensyTest
from larc_nodes.conv import candidates_to_msg, jdump, sec_to_stamp, tof_to_msg, yaw_to_quat, zed_to_pose_msg
from larc_nodes.images import rgb_to_image

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MujocoSimNode(Node):
    def __init__(self):
        super().__init__("mujoco_sim")
        p = self.declare_parameters("", [
            ("seed", 3), ("robot", "full"), ("cam_pitch_deg", 0.0), ("cam_yaw_deg", 180.0), ("cam_height", 0.35),
            ("cam_x", -0.19), ("cam_y", 0.0), ("zed_pose_hz", 30.0),
            ("real_time_factor", 1.0), ("zed_hz", 15.0), ("separator_hz", 30.0), ("benefits_hz", 5.0),
            ("tof_hz", 50.0), ("candidates_hz", 10.0), ("health_hz", 5.0), ("truth_hz", 20.0),
            ("extrinsic_error", True), ("publish_round", True), ("link_drop", [0.0, 0.0]),
            ("max_time", 600.0), ("render", True)])
        g = {x.name: x.value for x in p}
        self.g = g
        ld = tuple(g["link_drop"]) if g["link_drop"][1] > g["link_drop"][0] else None
        self.simcfg = SimConfig(seed=int(g["seed"]), robot=g["robot"], cam_pitch_deg=g["cam_pitch_deg"],
                                cam_yaw_deg=g["cam_yaw_deg"], cam_height=g["cam_height"], cam_x=g["cam_x"],
                                cam_y=g["cam_y"], extrinsic_error=g["extrinsic_error"],
                                link_drop=ld, max_time=g["max_time"])
        self.cmd = Twist()
        self.act = None
        self.estop = False
        self.lock = threading.Lock()
        self.pub = {
            "clock": self.create_publisher(Clock, "/clock", 10),
            "odom": self.create_publisher(Odometry, "/wheel/odom", 20),
            "imu": self.create_publisher(Imu, "/imu/zed", 50),
            "bno": self.create_publisher(Imu, "/imu/bno085", 20),
            "tof": self.create_publisher(ToFRanges, "/tof/ranges", 20),
            "ir": self.create_publisher(IRState, "/ir/state", 10),
            "health": self.create_publisher(RobotHealth, "/robot/health", 10),
            "zed": self.create_publisher(Image, "/zed/left/image_raw", 2),
            "sep": self.create_publisher(Image, "/camera/separator/image_raw", 2),
            "ben": self.create_publisher(Image, "/camera/benefits/image_raw", 2),
            "cand": self.create_publisher(BeanCandidates, "/vision/bean_candidates", 10),
            "truth": self.create_publisher(PoseStamped, "/sim/ground_truth", 10),
            "zpose": self.create_publisher(PoseStamped, "/zed/pose", 10),
            "status": self.create_publisher(String, "/sim/status", 10),
            "round": self.create_publisher(String, "/sim/round", LATCHED),
            "mround": self.create_publisher(String, "/mission/round", LATCHED),
        }
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(ActuatorCommand, "/actuators/cmd", self.on_act, 10)
        self.create_subscription(Bool, "/estop", self.on_estop, LATCHED)
        self.create_service(TeensyTest, "/teensy/test", self.on_test)
        self.pending_tests = []
        self.world = None
        self.ready = threading.Event()
        self.alive = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------------ inputs
    def on_cmd(self, m):
        with self.lock:
            self.cmd = m

    def on_act(self, m):
        with self.lock:
            self.act = m

    def on_estop(self, m):
        with self.lock:
            self.estop = bool(m.data)

    def on_test(self, req, res):
        """The sim has no motors/servos to test individually: accept the mechanism-level ones."""
        if req.test not in ("elevator", "servo_pose", "enc_zero", "estop", "tof_rescan", "bno_reset"):
            res.ok, res.message = False, f"'{req.test}' is hardware-only (sim accepts elevator/servo_pose/estop)"
            return res
        with self.lock:
            self.pending_tests.append((req.test, list(req.args)))
        res.ok, res.message = True, "ok (sim)"
        return res

    # ------------------------------------------------------------------ loop
    def run(self):
        try:
            self.world = w = SimWorld(self.simcfg)
        except Exception as e:      # noqa: BLE001
            self.get_logger().fatal(f"cannot build the MuJoCo world: {e}")
            raise
        g = self.g
        ri = w.round_info()
        self.pub["round"].publish(String(data=jdump(ri)))
        if g["publish_round"]:
            self.pub["mround"].publish(String(data=jdump({k: v for k, v in ri.items() if k != "start_sector"})))
        self.get_logger().info(f"sim ready: seed {ri['seed']} start sector {ri['start_sector']} boxes "
                               f"{ri['box_sectors']} pools {ri['pools']} (robot={g['robot']})")
        self.ready.set()
        dt = w.cfg.dt
        nxt = {k: 0.0 for k in ("zed", "sep", "ben", "tof", "cand", "health", "truth", "zpose")}
        hz = {"zed": g["zed_hz"], "sep": g["separator_hz"], "ben": g["benefits_hz"], "tof": g["tof_hz"],
              "cand": g["candidates_hz"], "health": g["health_hz"], "truth": g["truth_hz"], "zpose": g["zed_pose_hz"]}
        wall0, sim0 = time.monotonic(), w.t
        while self.alive and rclpy.ok():
            with self.lock:
                cmd, act, estop = self.cmd, self.act, self.estop
                tests, self.pending_tests = self.pending_tests, []
            w.estop = estop
            for name, args in tests:
                self._apply_test(w, name, args)
            kw = {}
            if act is not None:
                kw = dict(elevator=act.elevator or None, intake_lower=act.intake_lower, intake_upper=act.intake_upper,
                          separator=act.separator or "neutral",
                          doors={"benefit1": act.door_benefit1, "benefit2": act.door_benefit2})
            w.command(cmd.linear.x, cmd.linear.y, cmd.angular.z, **kw)
            w.step(dt)
            t = w.t
            st = sec_to_stamp(t)
            self.pub["clock"].publish(Clock(clock=st))
            self._odom_imu(w, st, dt)
            for k in nxt:
                if t + 1e-9 >= nxt[k] and hz[k] > 0:
                    nxt[k] = max(nxt[k] + 1.0 / hz[k], t)
                    getattr(self, f"_pub_{k}")(w, st)
            # pacing
            rtf = max(g["real_time_factor"], 1e-3)
            ahead = (t - sim0) / rtf - (time.monotonic() - wall0)
            if ahead > 0:
                time.sleep(ahead)
            elif ahead < -0.5:                  # cannot keep up: do not try to catch up later
                wall0, sim0 = time.monotonic(), t

    def _apply_test(self, w, name, args):
        if name == "elevator" and args:
            w.elev_target = 1.0 if args[0] > 0 else 0.0
        elif name == "estop":
            w.estop = bool(args[0]) if args else True
        elif name == "servo_pose" and len(args) >= 2:
            sid, pose = int(args[0]), int(args[1])
            if sid in (0, 1):
                w.flaps["upper" if sid == 0 else "lower"] = bool(pose)
            elif sid == 2:
                w.separator = {0: "neutral", 1: "left", 2: "right"}.get(pose, "neutral")
            elif sid in (3, 4):
                w.doors["benefit1" if sid == 3 else "benefit2"] = bool(pose)

    # ------------------------------------------------------------------ publishers
    def _odom_imu(self, w, st, dt):
        dx, dy = w.odometry(dt)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = st, "odom", "base_link"
        o.twist.twist.linear.x, o.twist.twist.linear.y = dx / dt, dy / dt
        q, gyro, acc = w.zed_imu()
        o.twist.twist.angular.z = 0.0 if w.wheels_still() else float(w.truth.w)
        self.pub["odom"].publish(o)
        m = Imu()
        m.header.stamp, m.header.frame_id = st, "zed2_imu_link"
        m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = (float(v) for v in q)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in acc)
        self.pub["imu"].publish(m)
        b = Imu()
        b.header.stamp, b.header.frame_id = st, "bno085_link"
        b.orientation = yaw_to_quat(float(w.bno_yaw()))
        b.angular_velocity_covariance[0] = b.linear_acceleration_covariance[0] = -1.0
        self.pub["bno"].publish(b)

    def _pub_zed(self, w, st):
        if self.g["render"] and self.pub["zed"].get_subscription_count():
            self.pub["zed"].publish(rgb_to_image(w.render_zed(), st, "zed2_left_camera_optical_frame"))

    def _pub_sep(self, w, st):
        if self.g["render"] and self.pub["sep"].get_subscription_count():
            self.pub["sep"].publish(rgb_to_image(w.render_separator(), st, "cam_separator"))

    def _pub_ben(self, w, st):
        if self.g["render"] and self.pub["ben"].get_subscription_count():
            self.pub["ben"].publish(rgb_to_image(w.render_benefits(), st, "cam_benefits"))

    def _pub_tof(self, w, st):
        r = w.tof()
        m = tof_to_msg(ToFRanges(), r)
        m.header.stamp, m.header.frame_id = st, "base_link"
        self.pub["tof"].publish(m)
        ir = IRState()
        ir.header.stamp = st
        irs = {k: (v is not None and v < 0.08) for k, v in r.items()}
        ir.front_left, ir.front_right, ir.rear_left, ir.rear_right = (irs["front_left"], irs["front_right"],
                                                                      irs["rear_left"], irs["rear_right"])
        self.pub["ir"].publish(ir)

    def _pub_cand(self, w, st):
        m = candidates_to_msg(BeanCandidates(), w.bean_candidates(), BeanCandidate)
        m.header.stamp, m.source = st, "sim_truth"
        self.pub["cand"].publish(m)

    def _pub_health(self, w, st):
        h = RobotHealth()
        h.header.stamp = st
        h.link_up, h.estop = bool(w.link_ok()), bool(w.estop)
        h.teensy_uptime_ms = int(w.t * 1000)
        h.reset_cause, h.bno_state, h.firmware = "power_on", "ok", "sim"
        h.tof_ok_mask, h.pca_ok, h.battery_v = 0x0F, True, 12.1
        el = w.elevator_state()
        if el == "moving":
            el = "moving_up" if (w.elev_target or 0) > w.elev_pos else "moving_down"
        h.elevator = el
        ls = w.limit_switches()
        h.limit_top, h.limit_bottom = ls["top"], ls["bottom"]
        cfg = K.OmniConfig()
        v = cfg.A @ np.array([w.truth.v[0], w.truth.v[1], w.truth.w])
        h.wheel_rpm = [float(r) for r in v / (math.pi * cfg.wheel_diameter) * 60.0]
        h.bno_yaw_deg = float(math.degrees(w.bno_yaw()))
        self.pub["health"].publish(h)

    def _pub_zpose(self, w, st):
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = st, "zed_map"
        zed_to_pose_msg(ps.pose, w.zed_sdk_pose())
        self.pub["zpose"].publish(ps)

    def _pub_truth(self, w, st):
        tr = w.truth
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = st, "map"
        ps.pose.position.x, ps.pose.position.y = float(tr.x), float(tr.y)
        ps.pose.orientation = yaw_to_quat(float(tr.th))
        self.pub["truth"].publish(ps)
        self._truth_n = getattr(self, "_truth_n", 0) + 1
        if self._truth_n % max(int(self.g["truth_hz"] / 2), 1) == 0:      # 2 Hz full status
            gt = w.ground_truth()
            gt["picks"] = w.picks[-40:]
            gt["deposits"] = w.deposits
            gt["bean_state"] = {f"{k[0]}:{k[1]}:{k[2]}": v for k, v in w.bean_state.items()}
            gt["start_sector"] = w.rnd.start_sector
            self.pub["status"].publish(String(data=jdump(gt)))

    def destroy_node(self):
        self.alive = False
        self.thread.join(timeout=2.0)
        if self.world is not None:
            self.world.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    n = MujocoSimNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
