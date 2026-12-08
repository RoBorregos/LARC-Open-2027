"""Localization EKF node: wheel odometry + ZED 2 IMU (400 Hz) + AI field detections (delayed fixes)
+ front ToFs -> /localization/pose, /localization/status, TF map -> base_link.

All the maths is larc_core.localization.LocalizationCore (the validated sim pipeline); this node
only moves data. Delayed camera fixes: FieldDetection.header.stamp is the image capture time and
the core replays the odometry/ToF history after it.

Subscribes  /wheel/odom (nav_msgs/Odometry, twist = body velocity), /imu/zed (sensor_msgs/Imu;
            without wheel odometry the heading still follows the gyro, the position stays put),
            /vision/detections (FieldDetection), /tof/ranges (ToFRanges), /cmd_vel (stop detection)
Publishes   /localization/pose (PoseWithCovarianceStamped), /localization/status, TF map->base_link
Service     /localization/init_control (InitControl): begin_init | shot | finish_init | disambiguate |
            init_from_pose [x, y, yaw] | set_estimate [x, y, yaw, (sx, sy, syaw_deg)] | clear_estimate | reset

cam_x / cam_y / cam_z are the ZED CENTRE in base_link (robot.yaml, what the ZED position calibration
measures); cam_yaw_deg 180 = the ZED looks backwards.
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from larc_core.localization import (LocalizationConfig, LocalizationCore, chassis_tilt_from_imu,
                                    yaw_rate_from_imu)
from larc_interfaces.msg import FieldDetection, LocalizationStatus, ToFRanges
from larc_interfaces.srv import InitControl

from .conv import jdump, msg_to_detection, msg_to_tof, stamp_to_sec, yaw_to_quat, zed_camera_params


ODOM_TIMEOUT_S = 0.25     # no /wheel/odom for this long: predict from the gyro alone
GYRO_ONLY_STEP_S = 0.02


class LocalizationNode(Node):
    def __init__(self):
        super().__init__("localization")
        p = self.declare_parameters("", [
            ("cam_x", -0.19), ("cam_y", 0.0), ("cam_z", 0.35), ("cam_pitch_deg", 0.0), ("cam_yaw_deg", 180.0),
            ("cam_fovy_deg", 70.0),
            ("cam_width", 672), ("cam_height_px", 376), ("use_tof", True), ("use_base", True),
            ("tilt_nuisance", True), ("tof_noise", 0.005), ("status_hz", 5.0), ("pose_hz", 50.0),
            ("map_frame", "map"), ("base_frame", "base_link"), ("publish_tf", True)])
        g = {x.name: x.value for x in p}
        lens = zed_camera_params(g)
        self.cfg = LocalizationConfig(cam_x=lens["x"], cam_y=lens["y"], cam_z=lens["z"],
                                      cam_pitch_deg=g["cam_pitch_deg"], cam_yaw_deg=g["cam_yaw_deg"],
                                      cam_fovy_deg=g["cam_fovy_deg"],
                                      cam_width=int(g["cam_width"]), cam_height_px=int(g["cam_height_px"]),
                                      use_tof=g["use_tof"], use_base=g["use_base"],
                                      tilt_nuisance=g["tilt_nuisance"], tof_noise=g["tof_noise"])
        self.core = LocalizationCore(self.cfg)
        self.map_frame, self.base_frame = g["map_frame"], g["base_frame"]
        self.publish_tf = g["publish_tf"]
        self.last_odom_t = None
        self.gyro_acc, self.gyro_n, self.last_gyro = 0.0, 0, 0.0
        self.cmd_zero = True
        self.last_imu_t = None
        self.gyro_only_t = None
        self.tilt = (0.0, 0.0)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, "/localization/pose", 10)
        self.pub_status = self.create_publisher(LocalizationStatus, "/localization/status", 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Odometry, "/wheel/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/zed", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(FieldDetection, "/vision/detections", self.on_det, 10)
        self.create_subscription(ToFRanges, "/tof/ranges", self.on_tof, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_service(InitControl, "/localization/init_control", self.on_init_control)
        self.create_timer(1.0 / g["status_hz"], self.publish_status)
        self.create_timer(1.0 / g["pose_hz"], self.publish_pose)
        self.get_logger().info(f"localization up (ZED centre {g['cam_x']:.3f} {g['cam_y']:.3f} {g['cam_z']:.3f}, "
                               f"pitch {g['cam_pitch_deg']} yaw {g['cam_yaw_deg']} deg)")

    # ------------------------------------------------------------------ inputs
    def on_cmd(self, m: Twist):
        self.cmd_zero = abs(m.linear.x) + abs(m.linear.y) + abs(m.angular.z) < 1e-9

    def on_imu(self, m: Imu):
        q = (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)
        if any(q):
            self.tilt = chassis_tilt_from_imu(q, self.cfg.cam_pitch_deg, self.cfg.cam_yaw_deg)
        w = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        self.last_gyro = yaw_rate_from_imu(w, self.cfg.cam_pitch_deg, self.cfg.cam_yaw_deg)
        self.gyro_acc += self.last_gyro
        self.gyro_n += 1
        t = stamp_to_sec(m.header.stamp)
        self.last_imu_t = t
        if self._odom_live(t):
            self.gyro_only_t = None
            return
        # no wheel odometry (Teensy unplugged or link down): keep the heading from the gyro alone
        if self.gyro_only_t is None:
            self.gyro_only_t = t
        elif t - self.gyro_only_t >= GYRO_ONLY_STEP_S:
            dt = min(t - self.gyro_only_t, 0.1)
            gz = self.gyro_acc / self.gyro_n
            self.gyro_acc, self.gyro_n = 0.0, 0
            self.gyro_only_t = t
            self.core.predict(t, 0.0, 0.0, gz, dt, False)

    def _odom_live(self, t: float) -> bool:
        return self.last_odom_t is not None and t - self.last_odom_t < ODOM_TIMEOUT_S

    def on_odom(self, m: Odometry):
        t = stamp_to_sec(m.header.stamp)
        if self.last_odom_t is None or t <= self.last_odom_t or t - self.last_odom_t > ODOM_TIMEOUT_S:
            self.last_odom_t = t             # first message, or odometry resumes after the gyro-only gap
            return
        dt = min(t - self.last_odom_t, 0.1)
        self.last_odom_t = t
        vx, vy = m.twist.twist.linear.x, m.twist.twist.linear.y
        gz = self.gyro_acc / self.gyro_n if self.gyro_n else self.last_gyro
        self.gyro_acc, self.gyro_n = 0.0, 0
        still = abs(vx) + abs(vy) < 1e-9 and abs(m.twist.twist.angular.z) < 1e-9
        self.core.predict(t, vx * dt, vy * dt, gz, dt, still and self.cmd_zero)

    def on_det(self, m: FieldDetection):
        self.core.on_detection(stamp_to_sec(m.header.stamp), msg_to_detection(m))

    def on_tof(self, m: ToFRanges):
        self.core.on_tof(stamp_to_sec(m.header.stamp), msg_to_tof(m))

    def on_init_control(self, req, res):
        t = self.core.t
        try:
            a = req.action
            if a == "begin_init":
                self.core.begin_init(t)
            elif a == "shot":
                self.core.request_shot(t)
            elif a == "finish_init":
                info = self.core.finish_init(t)
                res.message = jdump(info)
            elif a == "disambiguate":
                self.core.request_disambiguation(t)
            elif a == "init_from_pose":
                self.core.init_from_pose(t, list(req.args[:3]))
            elif a == "set_estimate":
                if len(req.args) < 3:
                    raise ValueError("set_estimate needs x, y, yaw")
                sd = list(req.args[3:6]) if len(req.args) >= 6 else [0.08, 0.08, 8.0]
                self.core.set_estimate(t, list(req.args[:3]), (sd[0], sd[1], math.radians(sd[2])))
                res.message = "estimate set" if self.core.state != self.core.TRACKING else "re-initialised"
            elif a == "clear_estimate":
                self.core.clear_estimate()
            elif a == "reset":
                self.core.reset()
            else:
                res.ok, res.message = False, f"unknown action {a}"
                return res
            res.ok = True
        except Exception as e:                       # noqa: BLE001 - report to the caller
            res.ok, res.message = False, str(e)
        return res

    # ------------------------------------------------------------------ outputs
    def publish_pose(self):
        # tracking, the init scan, or dead reckoning from an operator estimate (WebUI "Set pose")
        if self.core.ekf is None and self.core.state != self.core.INIT and self.core.estimate is None:
            return
        mu, P = self.core.pose(), self.core.cov()
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(mu[0]), float(mu[1])
        msg.pose.pose.orientation = yaw_to_quat(float(mu[2]))
        cov = np.zeros((6, 6))
        idx = (0, 1, 5)
        for i in range(3):
            for j in range(3):
                cov[idx[i], idx[j]] = P[i, j]
        msg.pose.covariance = cov.ravel().tolist()
        self.pub_pose.publish(msg)
        if self.tf is not None and self.core.initialized:
            tf = TransformStamped()
            tf.header = msg.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = float(mu[0]), float(mu[1])
            tf.transform.rotation = msg.pose.pose.orientation
            self.tf.sendTransform(tf)

    def publish_status(self):
        st = self.core.status()
        m = LocalizationStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state, m.initialized, m.ambiguous = st["state"], bool(st["initialized"]), bool(st["ambiguous"])
        m.shots = int(st["shots"])
        m.pose_sd = [float(v) for v in st["sd"]]
        m.odom_gains = [float(v) for v in st["gains"][:2]]
        m.tilt_roll_deg, m.tilt_pitch_deg = float(st["tilt_cal"][0]), float(st["tilt_cal"][1])
        s = st["stats"]
        m.fixes, m.rejected = int(s["fixes"]), int(s["rejected"])
        m.tof_fixes, m.edge_fixes = int(s["tof_fixes"]), int(s["tof_edge_fixes"])
        st["imu_tilt_deg"] = [math.degrees(self.tilt[0]), math.degrees(self.tilt[1])]
        st["events"] = self.core.events[-10:]
        m.detail_json = jdump(st)
        self.pub_status.publish(m)


def main(args=None):
    rclpy.init(args=args)
    n = LocalizationNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
