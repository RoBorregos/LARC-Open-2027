"""ZED 2 left image, rectified, without the ZED SDK: the camera is a plain UVC webcam over USB 2.

Over USB 2 the ZED 2 offers one mode, 1344x376 YUYV side-by-side (left | right, 672x376 each) at 15 fps,
which is exactly the VGA / 15 fps the robot uses. The SDK normally rectifies; here the factory
calibration file (SN<serial>.conf, the same one the SDK downloads) is used like zed-open-capture does:
OpenCV stereoRectify with zero disparity, alpha 0, then a remap of the left half.

Calibration lookup: an explicit path, else SN<serial>.conf in /usr/local/zed/settings or
~/.config/larc/zed, else a one-time download from calib.stereolabs.com, cached in the first writable one.
"""
from __future__ import annotations

import configparser
import os
import urllib.request
from dataclasses import dataclass

import cv2
import numpy as np

CALIB_DIRS = ("/usr/local/zed/settings", os.path.expanduser("~/.config/larc/zed"))
CALIB_URL = "https://calib.stereolabs.com/?SN={serial}"
RES = {"VGA": (672, 376), "HD": (1280, 720), "FHD": (1920, 1080), "2K": (2208, 1242)}


def camera_serial() -> str | None:
    """Serial of the attached ZED 2 / 2i, from its sensor MCU (HID_UNIQ), Linux only."""
    from larc_core.zed_hid_imu import HidrawDevice
    path = HidrawDevice.find()
    if not path:
        return None
    try:
        with open(f"/sys/class/hidraw/{os.path.basename(path)}/device/uevent") as f:
            for line in f:
                if line.startswith("HID_UNIQ="):
                    return line.split("=", 1)[1].strip() or None
    except OSError:
        return None
    return None


def find_calibration(serial: str, download: bool = True, dirs=CALIB_DIRS) -> str:
    name = f"SN{serial}.conf"
    for d in dirs:
        p = os.path.join(d, name)
        if os.path.isfile(p):
            return p
    if not download:
        raise FileNotFoundError(f"{name} not in {', '.join(dirs)}")
    with urllib.request.urlopen(CALIB_URL.format(serial=serial), timeout=20) as r:
        text = r.read().decode()
    if "[LEFT_CAM_VGA]" not in text:
        raise ValueError(f"no calibration for serial {serial} from calib.stereolabs.com")
    for d in dirs:
        try:
            os.makedirs(d, exist_ok=True)
            p = os.path.join(d, name)
            with open(p, "w") as f:
                f.write(text)
            return p
        except OSError:
            continue
    raise OSError(f"cannot write {name} to any of {', '.join(dirs)}")


@dataclass
class StereoCalib:
    K_left: np.ndarray
    D_left: np.ndarray
    K_right: np.ndarray
    D_right: np.ndarray
    R: np.ndarray            # right <- left rotation
    T: np.ndarray            # mm


def load_calibration(path: str, res: str = "VGA") -> StereoCalib:
    c = configparser.ConfigParser()
    if not c.read(path):
        raise FileNotFoundError(path)

    def cam(side):
        s = c[f"{side}_CAM_{res}"]
        K = np.array([[float(s["fx"]), 0, float(s["cx"])], [0, float(s["fy"]), float(s["cy"])], [0, 0, 1]])
        D = np.array([float(s[k]) for k in ("k1", "k2", "p1", "p2", "k3")])
        return K, D

    kl, dl = cam("LEFT")
    kr, dr = cam("RIGHT")
    st = c["STEREO"]
    R, _ = cv2.Rodrigues(np.array([float(st[f"RX_{res}"]), float(st[f"CV_{res}"]), float(st[f"RZ_{res}"])]))
    T = np.array([-float(st["Baseline"]), float(st["TY"]), float(st["TZ"])])
    return StereoCalib(kl, dl, kr, dr, R, T)


class LeftRectifier:
    """Side-by-side frame -> rectified left image + its pinhole intrinsics (no distortion)."""

    def __init__(self, calib: StereoCalib, size=RES["VGA"]):
        self.size = size
        R1, _, P1, _, _, _, _ = cv2.stereoRectify(calib.K_left, calib.D_left, calib.K_right, calib.D_right,
                                                 size, calib.R, calib.T.reshape(3, 1),
                                                 flags=cv2.CALIB_ZERO_DISPARITY,
                                                 alpha=0)
        self.K = P1[:, :3].copy()
        self.P = P1.copy()
        self.mx, self.my = cv2.initUndistortRectifyMap(calib.K_left, calib.D_left, R1, P1, size, cv2.CV_16SC2)

    @property
    def vfov_deg(self) -> float:
        return float(2 * np.degrees(np.arctan(self.size[1] / 2 / self.K[1, 1])))

    def __call__(self, side_by_side: np.ndarray) -> np.ndarray:
        w, h = self.size
        if side_by_side.shape[1] != 2 * w or side_by_side.shape[0] != h:
            raise ValueError(f"expected a {2 * w}x{h} side-by-side frame, got "
                             f"{side_by_side.shape[1]}x{side_by_side.shape[0]}")
        return cv2.remap(side_by_side[:, :w], self.mx, self.my, cv2.INTER_LINEAR)
