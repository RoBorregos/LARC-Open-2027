"""sensor_msgs/Image <-> numpy without cv_bridge (keeps the image small and Humble/Jazzy neutral)."""
from __future__ import annotations

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage, Image

_CH = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


def image_to_rgb(msg: Image) -> np.ndarray:
    enc = msg.encoding.lower()
    if enc not in _CH:
        raise ValueError(f"unsupported encoding {msg.encoding}")
    ch = _CH[enc]
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if enc == "rgb8":
        return a
    if enc == "bgr8":
        return a[..., ::-1].copy()
    if enc == "rgba8":
        return a[..., :3].copy()
    if enc == "bgra8":
        return a[..., 2::-1].copy()
    return np.repeat(a, 3, axis=2)


def rgb_to_image(img: np.ndarray, stamp, frame_id: str) -> Image:
    m = Image()
    m.header.stamp, m.header.frame_id = stamp, frame_id
    m.height, m.width = img.shape[:2]
    m.encoding, m.is_bigendian, m.step = "rgb8", 0, img.shape[1] * 3
    m.data = np.ascontiguousarray(img, np.uint8).tobytes()
    return m


def bgr_to_jpeg(img_bgr: np.ndarray, stamp, frame_id: str, quality: int = 70) -> CompressedImage:
    m = CompressedImage()
    m.header.stamp, m.header.frame_id = stamp, frame_id
    m.format = "jpeg"
    m.data = cv2.imencode(".jpg", img_bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()
    return m
