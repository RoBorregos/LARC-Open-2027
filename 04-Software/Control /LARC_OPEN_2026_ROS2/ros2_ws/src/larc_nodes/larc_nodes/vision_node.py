"""AI vision node.

ZED 2 left image -> TinyFieldSegNet (field_seg.onnx; TensorRT FP16 engine on the Orin, ONNX Runtime
or PyTorch elsewhere) -> tape / tree-base / corner floor points -> /vision/detections, stamped with
the capture time so the EKF can apply it as a delayed fix. Also:

  /camera/separator/image_raw -> bean colour (HSV, original xpgm approach) -> /vision/separator
  /camera/benefits/image_raw  -> rear box check (red/blue fraction + offset) -> /vision/benefits
  /vision/overlay/compressed     annotated ZED frame (mask + points + backend/FPS) for the WebUI

Bean candidates for the intake: the ZED at 45 deg cannot see beans on the trees (every ray points
>= 10 deg down), so /vision/bean_candidates comes from the intake pre-scan hook: on the real robot a
close-range camera / the separator camera node publishes it; in the sim, mujoco_sim publishes a
truth-based stand-in. See docs/HARDWARE_MAP.md.

Thresholds (tape_thr, base_thr, bean colour) can be changed live (ros2 param set / WebUI).
"""
from __future__ import annotations

import time

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu

from larc_core.bean_color import BeanColorConfig, classify
from larc_core.localization import chassis_tilt_from_imu
from larc_core.perception import FieldPerception
from larc_core.vision import CameraModel
from larc_interfaces.msg import BenefitsView, FieldDetection, SeparatorReading

from .conv import detection_to_msg, zed_camera_params
from .images import bgr_to_jpeg, image_to_rgb

LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)


def box_view(img_rgb, s_min=110, v_min=60, min_frac=0.06):
    """Rear camera: is a red or blue box behind us, and where (offset -1..1)."""
    hsv = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    sat = (s >= s_min) & (v >= v_min)
    masks = {"red": sat & ((h <= 8) | (h >= 170)), "blue": sat & (h >= 95) & (h <= 130)}
    best = max(masks, key=lambda k: masks[k].mean())
    m = masks[best]
    if m.mean() < min_frac:
        return False, "none", 0.0
    cols = np.nonzero(m.any(axis=0))[0]
    cx = 0.5 * (cols.min() + cols.max())
    return True, best, float(2 * cx / img_rgb.shape[1] - 1)


class VisionNode(Node):
    def __init__(self):
        super().__init__("vision")
        p = self.declare_parameters("", [
            ("detector", "ai"), ("backend", "auto"), ("weights", ""), ("fp16", True), ("use_base", True),
            ("tape_thr", 0.45), ("base_thr", 0.50), ("cam_x", -0.19), ("cam_y", 0.0), ("cam_z", 0.35),
            ("cam_pitch_deg", 0.0), ("cam_yaw_deg", 180.0), ("cam_fovy_deg", 70.0), ("cam_width", 672), ("cam_height_px", 376),
            ("overlay_hz", 8.0), ("overlay_quality", 70), ("imu_level", True),
            ("bean_min_fraction", 0.12), ("bean_s_min", 90), ("bean_v_min", 70), ("bean_v_black_max", 60),
            ("separator_enabled", True), ("benefits_enabled", True)])
        g = {x.name: x.value for x in p}
        self.g = g
        # cam_x / cam_y / cam_z: ZED centre in base_link (robot.yaml); the left image starts at the left lens
        cam = CameraModel(width=int(g["cam_width"]), height=int(g["cam_height_px"]), fovy_deg=g["cam_fovy_deg"],
                          **zed_camera_params(g))
        self.perc = FieldPerception(cam, detector=g["detector"], backend=g["backend"], weights=g["weights"] or None,
                                    use_base=g["use_base"], tape_thr=g["tape_thr"], base_thr=g["base_thr"],
                                    fp16=g["fp16"])
        for e in self.perc.load_errors:
            self.get_logger().warn(e)
        self.get_logger().info(f"field detector: {self.perc.detector} backend={self.perc.backend}")
        self.bean_cfg = BeanColorConfig(min_fraction=g["bean_min_fraction"], s_min=int(g["bean_s_min"]),
                                        v_min=int(g["bean_v_min"]), v_black_max=int(g["bean_v_black_max"]))
        self.tilt = (0.0, 0.0)
        self.next_overlay = 0.0
        self.fps_t, self.fps_n, self.fps = time.monotonic(), 0, 0.0
        self.pub_det = self.create_publisher(FieldDetection, "/vision/detections", 10)
        self.pub_ov = self.create_publisher(CompressedImage, "/vision/overlay/compressed", 2)
        self.pub_sep = self.create_publisher(SeparatorReading, "/vision/separator", 10)
        self.pub_ben = self.create_publisher(BenefitsView, "/vision/benefits", 10)
        self.create_subscription(Image, "/zed/left/image_raw", self.on_zed, LATEST)
        self.create_subscription(Imu, "/imu/zed", self.on_imu, LATEST)
        if g["separator_enabled"]:
            self.create_subscription(Image, "/camera/separator/image_raw", self.on_sep, LATEST)
        if g["benefits_enabled"]:
            self.create_subscription(Image, "/camera/benefits/image_raw", self.on_ben, LATEST)
        self.add_on_set_parameters_callback(self.on_params)

    def on_params(self, params):
        for prm in params:
            if prm.name == "tape_thr":
                self.perc.tape_thr = float(prm.value)
            elif prm.name == "base_thr":
                self.perc.base_thr = float(prm.value)
            elif prm.name == "use_base":
                self.perc.use_base = bool(prm.value)
            elif prm.name == "imu_level":
                self.g["imu_level"] = bool(prm.value)
            elif prm.name.startswith("bean_"):
                attr = prm.name[5:]
                setattr(self.bean_cfg, attr, type(getattr(self.bean_cfg, attr))(prm.value))
        return SetParametersResult(successful=True)

    def on_imu(self, m: Imu):
        q = (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)
        if any(q):
            self.tilt = chassis_tilt_from_imu(q, self.g["cam_pitch_deg"], self.g["cam_yaw_deg"])

    def on_zed(self, m: Image):
        img = image_to_rgb(m)
        pitch, roll = self.tilt if self.g["imu_level"] else (0.0, 0.0)
        d, raw, info = self.perc.process(img, pitch, roll)
        out = detection_to_msg(FieldDetection(), d, info, pitch, roll)
        out.header = m.header
        self.pub_det.publish(out)
        self.fps_n += 1
        now = time.monotonic()
        if now - self.fps_t > 1.0:
            self.fps, self.fps_n, self.fps_t = self.fps_n / (now - self.fps_t), 0, now
        if now >= self.next_overlay and self.pub_ov.get_subscription_count() > 0:
            self.next_overlay = now + 1.0 / max(self.g["overlay_hz"], 0.1)
            info = dict(info, fps=self.fps)
            self.pub_ov.publish(bgr_to_jpeg(self.perc.overlay(img, raw, info), m.header.stamp, m.header.frame_id,
                                            int(self.g["overlay_quality"])))

    def on_sep(self, m: Image):
        col, conf = classify(image_to_rgb(m), self.bean_cfg)
        out = SeparatorReading()
        out.header, out.color, out.confidence = m.header, col, float(conf)
        self.pub_sep.publish(out)

    def on_ben(self, m: Image):
        vis, col, off = box_view(image_to_rgb(m))
        out = BenefitsView()
        out.header, out.box_visible, out.box_color, out.offset = m.header, vis, col, off
        self.pub_ben.publish(out)


def main(args=None):
    rclpy.init(args=args)
    n = VisionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
