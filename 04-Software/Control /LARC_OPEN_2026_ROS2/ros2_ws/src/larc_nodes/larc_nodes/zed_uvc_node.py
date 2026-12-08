"""ZED 2 left image over USB 2 as a UVC webcam, rectified with the factory calibration (larc_core.zed_uvc).

Publishes  ~topic      (default /zed/uvc/left/image_rect_color, sensor_msgs/Image bgr8, 672x376 @ 15 fps)
           ~info_topic (default /zed/uvc/left/camera_info: rectified pinhole, no distortion)
Stands in for the zed_wrapper's /zed/zed_node/left/image_rect_color when the camera cannot stream over
USB 3 (robot.launch.py zed_source:=usb2). No depth and no positional tracking: those need the SDK.
"""
import array
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from larc_core.zed_uvc import RES, LeftRectifier, camera_serial, find_calibration, load_calibration


class ZedUvcNode(Node):
    def __init__(self):
        super().__init__("zed_uvc")
        p = {k: self.declare_parameter(k, v).value for k, v in (
            ("device", "/dev/video_zed"), ("calib_file", ""), ("serial", ""), ("fps", 15.0),
            ("frame_id", "zed2_left_camera_optical_frame"),
            ("topic", "/zed/uvc/left/image_rect_color"), ("info_topic", "/zed/uvc/left/camera_info"))}
        self.p = p
        self.size = RES["VGA"]
        self.rect = self._rectifier()
        self.get_logger().info(f"rectified left {self.size[0]}x{self.size[1]}, fx {self.rect.K[0, 0]:.1f}, "
                               f"vertical FOV {self.rect.vfov_deg:.1f} deg")
        self.pub = self.create_publisher(Image, p["topic"], qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, p["info_topic"], qos_profile_sensor_data)
        self.info = self._camera_info()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def _rectifier(self):
        path = self.p["calib_file"]
        if not path:
            serial = self.p["serial"] or camera_serial()
            if not serial:
                raise RuntimeError("ZED serial unknown (sensor HID not found): set calib_file or serial")
            path = find_calibration(serial)
        self.get_logger().info(f"calibration {path}")
        return LeftRectifier(load_calibration(path, "VGA"), self.size)

    def _camera_info(self):
        m = CameraInfo()
        m.header.frame_id = self.p["frame_id"]
        m.width, m.height = self.size
        m.distortion_model = "plumb_bob"
        m.d = [0.0] * 5
        m.k = [float(v) for v in self.rect.K.flatten()]
        m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.p = [float(v) for v in self.rect.P.flatten()]
        return m

    def _open(self):
        cap = cv2.VideoCapture(self.p["device"], cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 2 * self.size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        cap.set(cv2.CAP_PROP_FPS, float(self.p["fps"]))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            cap.release()
            raise OSError(f"cannot open {self.p['device']}")
        return cap

    def run(self):
        while not self.stop.is_set() and rclpy.ok():
            try:
                cap = self._open()
            except OSError as e:
                self.get_logger().warn(f"{e}; retrying in 2 s", throttle_duration_sec=30.0)
                self.stop.wait(2.0)
                continue
            self.get_logger().info(f"streaming {self.p['device']}")
            fails = 0
            try:
                while not self.stop.is_set():
                    ok, frame = cap.read()
                    stamp = self.get_clock().now().to_msg()
                    if not ok or frame is None:
                        fails += 1
                        if fails > 15:
                            raise OSError("no frames")
                        time.sleep(0.05)
                        continue
                    fails = 0
                    self.publish(self.rect(frame), stamp)
            except Exception as e:   # noqa: BLE001 - unplugged / wrong mode: reopen
                self.get_logger().warn(f"ZED video lost ({e}); reopening")
            finally:
                cap.release()
            self.stop.wait(1.0)

    def publish(self, img, stamp):
        m = Image()
        m.header.stamp, m.header.frame_id = stamp, self.p["frame_id"]
        m.height, m.width = img.shape[:2]
        m.encoding, m.is_bigendian, m.step = "bgr8", 0, img.shape[1] * 3
        buf = array.array("B")              # rclpy checks bytes/lists element by element (~130 ms per frame
        buf.frombytes(np.ascontiguousarray(img).tobytes())   # on the Orin); an array('B') is taken as is
        m.data = buf
        self.pub.publish(m)
        self.info.header.stamp = stamp
        self.pub_info.publish(self.info)

    def destroy_node(self):
        self.stop.set()
        self.thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ZedUvcNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
