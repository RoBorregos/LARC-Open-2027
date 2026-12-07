"""ZED 2 IMU over USB HID, without the ZED SDK (larc_core.zed_hid_imu).

Publishes  ~topic (default /zed/imu_hid/data, sensor_msgs/Imu, frame zed2_imu_link): the same content as the
           zed_wrapper's /zed/zed_node/imu/data (bias-corrected angular velocity, linear acceleration,
           gravity-aligned orientation), so robot.launch.py zed_imu:=hid can feed localization / vision /
           mission with it while the camera itself cannot stream (USB 2 link, no SDK).

The camera must stay still for `calib_s` after (re)connecting: that is the gyro bias calibration.
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from larc_core.zed_hid_imu import DEFAULT_AXES, ImuFilter, ZedImuStream

GYRO_NOISE_DPS_RTHZ = 0.0065     # measured (tools/zed_imu_probe.py)
ACC_NOISE_UG_RTHZ = 120.0


class ZedImuNode(Node):
    def __init__(self):
        super().__init__("zed_imu")
        p = {k: self.declare_parameter(k, v).value for k, v in (
            ("topic", "/zed/imu_hid/data"), ("frame_id", "zed2_imu_link"), ("device", ""),
            ("axes", list(DEFAULT_AXES)), ("gyro_scale", 1.025), ("acc_scale", 1.0),
            ("calib_s", 2.0), ("tilt_tau_s", 1.0), ("decimation", 2))}
        self.frame = p["frame_id"]
        self.device = p["device"] or None
        self.decim = max(1, int(p["decimation"]))
        self.filter_args = dict(axes=p["axes"], gyro_scale=p["gyro_scale"], acc_scale=p["acc_scale"],
                                calib_s=p["calib_s"], tilt_tau_s=p["tilt_tau_s"])
        ImuFilter(**self.filter_args)                        # fail fast on bad axes
        self.pub = self.create_publisher(Imu, p["topic"], qos_profile_sensor_data)
        rate = 400.0 / self.decim
        self.gyro_var = (math.radians(GYRO_NOISE_DPS_RTHZ) * math.sqrt(rate / 2)) ** 2
        self.acc_var = (ACC_NOISE_UG_RTHZ * 1e-6 * 9.81 * math.sqrt(rate / 2)) ** 2
        self.stop = threading.Event()
        self.count = 0
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()
        self.create_timer(10.0, self.report)
        self._last_count, self._last_t = 0, time.monotonic()

    def report(self):
        now = time.monotonic()
        hz = (self.count - self._last_count) / (now - self._last_t)
        self._last_count, self._last_t = self.count, now
        if hz > 0:
            self.get_logger().debug(f"publishing {hz:.0f} Hz")

    def run(self):
        while not self.stop.is_set() and rclpy.ok():
            try:
                stream = ZedImuStream(self.device)
            except Exception as e:   # noqa: BLE001 - not plugged in, no permission: retry
                self.get_logger().warn(f"ZED sensor device not available ({e}); retrying in 2 s",
                                       throttle_duration_sec=30.0)
                self.stop.wait(2.0)
                continue
            filt = ImuFilter(**self.filter_args)
            self.get_logger().info(f"ZED IMU over HID: streaming; keep the camera still "
                                   f"{self.filter_args['calib_s']:.0f} s for the gyro bias")
            try:
                self.pump(stream, filt)
            except Exception as e:   # noqa: BLE001 - unplugged mid-stream
                self.get_logger().warn(f"ZED IMU stream lost ({e}); reconnecting")
            finally:
                try:
                    stream.close()
                except Exception:   # noqa: BLE001
                    pass
            self.stop.wait(1.0)

    def pump(self, stream, filt):
        acc_w, acc_a, n, logged = [0.0] * 3, [0.0] * 3, 0, False
        while not self.stop.is_set():
            s = stream.read(1.0)
            if s is None:
                continue
            out = filt.update(s)
            if out is None:
                continue
            if not logged:
                b = [math.degrees(v) for v in filt.bias]
                self.get_logger().info("gyro bias calibrated [%+.3f %+.3f %+.3f] deg/s, publishing" % tuple(b))
                logged = True
            q, w, a = out
            for i in range(3):
                acc_w[i] += w[i]
                acc_a[i] += a[i]
            n += 1
            if n < self.decim:
                continue
            m = Imu()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.frame
            m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = q
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (v / n for v in acc_w)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (v / n for v in acc_a)
            m.orientation_covariance = [math.radians(0.5) ** 2, 0.0, 0.0, 0.0, math.radians(0.5) ** 2, 0.0,
                                        0.0, 0.0, 1e3]       # yaw is gyro-integrated: no absolute reference
            m.angular_velocity_covariance = [self.gyro_var, 0.0, 0.0, 0.0, self.gyro_var, 0.0, 0.0, 0.0,
                                             self.gyro_var]
            m.linear_acceleration_covariance = [self.acc_var, 0.0, 0.0, 0.0, self.acc_var, 0.0, 0.0, 0.0,
                                                self.acc_var]
            self.pub.publish(m)
            self.count += 1
            acc_w, acc_a, n = [0.0] * 3, [0.0] * 3, 0

    def destroy_node(self):
        self.stop.set()
        self.thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ZedImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
