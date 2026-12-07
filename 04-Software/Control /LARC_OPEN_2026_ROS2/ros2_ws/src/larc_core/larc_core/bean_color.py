"""Bean colour classification for the separator C920 (and any close-up bean view).

HSV thresholds on the central region of interest, the same approach as the original
xpgm separator vision. The thresholds live in config/vision.yaml and can be tuned live from
the WebUI (Component Tests -> Camera / AI thresholds).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

COLORS = ("red", "orange", "yellow", "green", "blue", "black")


@dataclass
class BeanColorConfig:
    roi: tuple = (0.30, 0.30, 0.70, 0.70)        # x0, y0, x1, y1 as fractions of the image
    min_fraction: float = 0.12                   # of ROI pixels that must be "bean" to count
    s_min: int = 90                              # saturation for chromatic beans
    v_black_max: int = 60                        # value below which a pixel is "black"
    v_min: int = 70
    # OpenCV hue (0..180) ranges
    hue: dict = field(default_factory=lambda: {
        "red": [(0, 7), (170, 180)], "orange": [(8, 19)], "yellow": [(20, 34)],
        "green": [(35, 85)], "blue": [(95, 130)]})


def classify(img_rgb: np.ndarray, cfg: BeanColorConfig | None = None) -> tuple[str, float]:
    """-> (colour or "none", confidence 0..1)."""
    cfg = cfg or BeanColorConfig()
    H, W = img_rgb.shape[:2]
    x0, y0, x1, y1 = (int(cfg.roi[0] * W), int(cfg.roi[1] * H), int(cfg.roi[2] * W), int(cfg.roi[3] * H))
    roi = img_rgb[y0:y1, x0:x1]
    hsv = cv2.cvtColor(roi, cv2.COLOR_RGB2HSV).reshape(-1, 3).astype(int)
    h, s, v = hsv[:, 0], hsv[:, 1], hsv[:, 2]
    n = max(len(h), 1)
    counts = {}
    chroma = (s >= cfg.s_min) & (v >= cfg.v_min)
    for name, ranges in cfg.hue.items():
        m = np.zeros(len(h), bool)
        for lo, hi in ranges:
            m |= (h >= lo) & (h <= hi)
        counts[name] = int((m & chroma).sum())
    counts["black"] = int((v <= cfg.v_black_max).sum())
    best = max(counts, key=counts.get)
    frac = counts[best] / n
    if frac < cfg.min_fraction:
        return "none", frac
    return best, min(1.0, frac / 0.5)
