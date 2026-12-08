"""ZED 2 / 2i IMU read straight from the camera's sensor MCU over USB HID, without the ZED SDK.

The camera video needs USB 3 + the SDK; the sensor MCU is a separate USB HID device (2b03:f781 ZED 2,
2b03:f786 ZED 2i) that also works over USB 2. Protocol from Stereolabs' open-source zed-open-capture
(include/sensorcapture_def.hpp, src/sensorcapture.cpp):

  feature report 0x32 [1|0]   start / stop the sensor stream
  feature report 0x21 [0xF2]  keep-alive ping, about once a second, or the MCU stops streaming
  input report  0x01          one packed RawData sample, ~400 Hz

Raw values are NOT factory-calibrated (the SDK applies that): measured on serial 21904602 the gyro reads
2.5 % low (3 turns = 1053 deg), so the default gyro gain is 1.025; the accelerometer reads |g| 0.5 % low,
which does not matter for tilt. Bias, noise and drift were good (tools/zed_imu_probe.py): 400 Hz with no
gaps, gyro noise ~0.0065 deg/s/sqrtHz, bias ~0.15 deg/s, drift 0.06 deg/min after bias calibration.

ImuFilter turns samples into what /zed/zed_node/imu/data carries: imu_link angular velocity (bias
removed), linear acceleration, and a gravity-aligned orientation (complementary filter: roll/pitch from
gravity, yaw integrated from the gyro and therefore drifting, as with any 6-axis IMU).
"""
from __future__ import annotations

import glob
import math
import os
import select
import struct
from dataclasses import dataclass

import numpy as np

VENDOR = 0x2B03
PIDS = {0xF781: "ZED 2", 0xF786: "ZED 2i"}
REP_SENSOR_DATA, REP_REQUEST_SET, REP_STREAM_STATUS, RQ_PING = 0x01, 0x21, 0x32, 0xF2
GRAVITY = 9.8189                         # zed-open-capture DEFAULT_GRAVITY
ACC_SCALE = GRAVITY * 8.0 / 32768.0      # m/s^2 per LSB (+-4 g)
GYRO_SCALE = 1000.0 / 32768.0            # deg/s per LSB (+-1000 deg/s)
TS_SCALE_S = 39062.5e-9                  # s per MCU tick
# struct RawData, #pragma pack(1): id, imu_not_valid, timestamp, gX gY gZ aX aY aZ, frame_sync,
# sync_capabilities, frame_sync_count, imu_temp, mag_valid, mX mY mZ, camera_moving, moving_count,
# camera_falling, falling_count, env_valid, temp, press, humid, temp_cam_left, temp_cam_right
RAW = struct.Struct("<BBQ6hBBIhB3hBIBIBhIIhh")
assert RAW.size == 62

# imu_link (x forward out of the lenses, y left, z up) from the chip's raw axes, for the ZED 2, measured
# on the robot 2026-12-07: camera upright -> raw accel x = -g (raw -x is up); lifting the side the lenses
# face -> raw z went negative (raw -z is forward); y follows from a right-handed frame.
DEFAULT_AXES = ("-z", "-y", "-x")


@dataclass
class Sample:
    t: float               # MCU time, s
    gyro_dps: tuple        # raw axes, deg/s
    acc: tuple             # raw axes, m/s^2
    temp_c: float


def parse_report(buf: bytes) -> Sample | None:
    """One HID input report -> Sample, or None if it is not a fresh IMU sample."""
    if len(buf) < RAW.size or buf[0] != REP_SENSOR_DATA:
        return None
    f = RAW.unpack_from(bytes(buf[:RAW.size]))
    if f[1] == 1:          # imu_not_valid: the MCU repeated an old sample
        return None
    return Sample(f[2] * TS_SCALE_S, tuple(v * GYRO_SCALE for v in f[3:6]),
                  tuple(v * ACC_SCALE for v in f[6:9]), f[12] * 0.01)


def axes_matrix(axes) -> np.ndarray:
    """("-z", "-y", "-x") -> R with v_imu_link = R @ v_raw. Must be a proper rotation."""
    if len(axes) != 3:
        raise ValueError("axes needs three entries, e.g. ['-z', '-y', '-x']")
    R = np.zeros((3, 3))
    for row, a in enumerate(axes):
        a = a.strip().lower()
        sign = -1.0 if a.startswith("-") else 1.0
        R[row, "xyz".index(a[-1])] = sign
    if abs(np.linalg.det(R) - 1.0) > 1e-9:
        raise ValueError(f"axes {list(axes)} is not a right-handed rotation (mirror or repeated axis)")
    return R


def _quat_from_R(R: np.ndarray):
    """Rotation matrix -> (x, y, z, w)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def _exp_so3(w: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(w))
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-9:
        return np.eye(3) + K
    K /= th
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)


class ImuFilter:
    """Samples -> (orientation xyzw world<-imu_link, angular velocity rad/s, linear acceleration m/s^2).

    Gyro bias: averaged over the first `calib_s` of stillness, then refined slowly whenever the camera is
    still (gyro within still_dps of the bias and |a| within still_g of 1 g for still_s). A gyro reading above
    max_bias_dps is never taken as bias (a steady turn would otherwise look still against its own mean). The orientation is
    integrated from the gyro and pulled towards gravity with time constant `tilt_tau_s`, only while the
    accelerometer reads close to 1 g (not while accelerating).
    """

    def __init__(self, axes=DEFAULT_AXES, gyro_scale=1.025, acc_scale=1.0, calib_s=2.0, tilt_tau_s=1.0,
                 still_dps=1.5, still_g=0.05, still_s=1.0, bias_tau_s=20.0, max_bias_dps=2.0):
        self.R = axes_matrix(axes)
        self.gyro_scale, self.acc_scale = gyro_scale, acc_scale
        self.calib_s, self.tilt_tau_s = calib_s, tilt_tau_s
        self.still_rad = math.radians(still_dps)
        self.max_bias_rad = math.radians(max_bias_dps)
        self.still_g, self.still_s, self.bias_tau_s = still_g, still_s, bias_tau_s
        self.bias = np.zeros(3)            # rad/s, imu_link
        self.calibrated = False
        self._calib_sum, self._calib_n, self._calib_t0 = np.zeros(3), 0, None
        self._still_since = None
        self._t = None
        self.Rwb = None                    # world <- imu_link

    def _level_from_acc(self, a):
        """Orientation with zero yaw whose z axis is along the measured up vector."""
        z = a / np.linalg.norm(a)
        x = np.array([1.0, 0, 0]) - z[0] * z
        if np.linalg.norm(x) < 1e-6:
            x = np.array([0, 1.0, 0]) - z[1] * z
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return np.vstack([x, y, z])        # rows: world axes in imu coordinates -> Rwb = this

    def update(self, s: Sample):
        """Returns (quat xyzw, gyro rad/s, acc m/s^2) or None while calibrating."""
        w = self.gyro_scale * np.radians(self.R @ np.asarray(s.gyro_dps))
        a = self.acc_scale * (self.R @ np.asarray(s.acc))
        dt = 0.0 if self._t is None else max(0.0, min(s.t - self._t, 0.05))
        self._t = s.t
        an = float(np.linalg.norm(a))
        g_ok = abs(an / GRAVITY - 1.0) < self.still_g

        if not self.calibrated:            # startup: needs the camera still for calib_s
            moving = (not g_ok) or np.linalg.norm(w) > self.max_bias_rad or (self._calib_n and np.linalg.norm(w - self._calib_sum / self._calib_n)
                                    > self.still_rad)
            if moving or self._calib_t0 is None:
                self._calib_sum, self._calib_n, self._calib_t0 = np.zeros(3), 0, s.t
            self._calib_sum += w
            self._calib_n += 1
            if s.t - self._calib_t0 >= self.calib_s:
                self.bias = self._calib_sum / self._calib_n
                self.Rwb = self._level_from_acc(a)
                self.calibrated = True
            return None

        wc = w - self.bias
        if g_ok and np.linalg.norm(wc) < self.still_rad and np.linalg.norm(w) < self.max_bias_rad:
            self._still_since = s.t if self._still_since is None else self._still_since
            if s.t - self._still_since >= self.still_s and dt > 0:
                self.bias += (w - self.bias) * (dt / self.bias_tau_s)
        else:
            self._still_since = None

        self.Rwb = self.Rwb @ _exp_so3(wc * dt)
        if g_ok and dt > 0:                # tilt correction: rotate measured up towards world z
            up_w = self.Rwb @ (a / an)
            err = np.cross(up_w, np.array([0, 0, 1.0]))
            self.Rwb = _exp_so3(err * (dt / self.tilt_tau_s)) @ self.Rwb
        u, _, vt = np.linalg.svd(self.Rwb)                   # keep it a rotation
        self.Rwb = u @ vt
        return _quat_from_R(self.Rwb), wc, a


# ---------------------------------------------------------------------------------------------- devices
def _hidiocsfeature(n):
    return (3 << 30) | (n << 16) | (ord("H") << 8) | 0x06    # _IOC(_IOC_READ|_IOC_WRITE, 'H', 0x06, n)


class HidrawDevice:
    """Linux /dev/hidrawN, no extra packages."""

    def __init__(self, path=None):
        self.path = path or self.find()
        if not self.path:
            raise OSError("no ZED 2 / 2i sensor device (2b03:f781/f786) under /sys/class/hidraw")
        self.fd = os.open(self.path, os.O_RDWR)
        self.model = "ZED"

    @staticmethod
    def find():
        for d in sorted(glob.glob("/sys/class/hidraw/hidraw*")):
            try:
                with open(os.path.join(d, "device", "uevent")) as f:
                    ue = f.read()
            except OSError:
                continue
            for line in ue.splitlines():
                if line.startswith("HID_ID="):
                    _, vid, pid = line.split("=", 1)[1].split(":")
                    if int(vid, 16) == VENDOR and int(pid, 16) in PIDS:
                        return "/dev/" + os.path.basename(d)
        return None

    def feature(self, data):
        import fcntl
        buf = bytearray(data)
        fcntl.ioctl(self.fd, _hidiocsfeature(len(buf)), buf)

    def read(self, timeout_s=1.0):
        r, _, _ = select.select([self.fd], [], [], timeout_s)
        return os.read(self.fd, 64) if r else b""

    def close(self):
        os.close(self.fd)


class HidapiDevice:
    """Any OS with `pip install hidapi` (the laptop)."""

    def __init__(self, path=None):
        import hid
        for d in hid.enumerate(VENDOR):
            if d["product_id"] in PIDS:
                self.dev = hid.device()
                self.dev.open_path(d["path"])
                self.model = PIDS[d["product_id"]]
                return
        raise OSError("no ZED 2 / 2i sensor device (2b03:f781/f786) found")

    def feature(self, data):
        self.dev.send_feature_report(list(data))

    def read(self, timeout_s=1.0):
        return bytes(self.dev.read(64, int(timeout_s * 1000)))

    def close(self):
        self.dev.close()


def open_device(path=None):
    return HidrawDevice(path) if os.path.isdir("/sys/class/hidraw") else HidapiDevice(path)


class ZedImuStream:
    """Opens the sensor MCU, starts the stream, keeps it alive and yields Samples."""

    def __init__(self, path=None):
        self.dev = open_device(path)
        self.dev.feature([REP_STREAM_STATUS, 1])
        self._n = 0

    def read(self, timeout_s=1.0) -> Sample | None:
        self._n += 1
        if self._n % 400 == 0:
            self.dev.feature([REP_REQUEST_SET, RQ_PING])
        buf = self.dev.read(timeout_s)
        if not buf:
            raise TimeoutError("no data from the ZED sensor MCU")
        return parse_report(buf)

    def close(self):
        try:
            self.dev.feature([REP_STREAM_STATUS, 0])
        finally:
            self.dev.close()
