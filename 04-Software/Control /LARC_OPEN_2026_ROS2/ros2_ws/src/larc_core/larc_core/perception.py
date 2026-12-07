"""FieldPerception: ZED left image + chassis tilt -> localization Detection.

One wrapper over the two validated detectors, used by the ROS vision node and the headless
pipeline:
  "ai"        TinyFieldSegNet (field_seg.onnx / TensorRT FP16 engine / PyTorch), tape + tree
              base + base corners; backend auto-selects TensorRT > ONNX Runtime CUDA > CPU
  "classical" the HSV/run-length tape detector + base-contact line fit (no model needed)
"""
from __future__ import annotations

import time

import cv2
import numpy as np

from .localization import Detection
from .vision import CameraModel, FloorProjector, detect_base_contact, detect_tape


class FieldPerception:
    def __init__(self, cam: CameraModel, detector: str = "ai", backend: str = "auto", weights=None,
                 use_base: bool = True, tape_thr: float = 0.45, base_thr: float = 0.50, fp16: bool = True,
                 seed: int = 0):
        self.cam = cam
        self.proj = FloorProjector(cam)
        self.use_base = use_base
        self.tape_thr, self.base_thr = tape_thr, base_thr
        self.rng = np.random.default_rng(seed)
        self.ai = None
        self.detector = detector
        self.load_errors = []
        if detector == "ai":
            try:
                from .ai_detector import AIFieldDetector
                self.ai = AIFieldDetector(weights, fp16=fp16, backend=backend)
                self.load_errors = list(getattr(self.ai, "load_errors", []))
            except Exception as e:          # no runtime available: fall back, say so
                self.load_errors.append(f"AI detector unavailable ({e}); using classical")
                self.detector = "classical"
        self.last_ms = 0.0

    @property
    def backend(self):
        return self.ai.backend if self.ai is not None else "classical"

    def process(self, img_rgb: np.ndarray, pitch: float, roll: float):
        """-> (Detection, raw detection object, info dict)."""
        t0 = time.perf_counter()
        if self.ai is not None:
            raw = self.ai.detect(img_rgb, self.proj, pitch, roll, rng=self.rng, use_base=self.use_base,
                                 tape_thr=self.tape_thr, base_thr=self.base_thr)
            infer_ms = float(raw.infer_ms)
        else:
            raw = detect_tape(img_rgb, self.proj, pitch, roll, rng=self.rng)
            z2, z1 = np.zeros((0, 2)), np.zeros(0)
            raw.bpts, raw.bsig, raw.cpts, raw.csig = (detect_base_contact(img_rgb, self.proj, pitch, roll)
                                                      if self.use_base else (z2, z1, z2, z1))
            infer_ms = 0.0
        total_ms = 1000 * (time.perf_counter() - t0)
        self.last_ms = total_ms
        d = Detection.from_tape(raw)
        info = {"backend": self.backend, "infer_ms": infer_ms, "total_ms": total_ms,
                "n_tape": int(len(d.pts)), "n_edge": int(len(d.epts)), "n_base": int(len(d.bpts)),
                "n_corner": int(len(d.cpts))}
        return d, raw, info

    def overlay(self, img_rgb: np.ndarray, raw, info: dict | None = None) -> np.ndarray:
        """BGR image with the AI mask and detected points drawn (WebUI live feed)."""
        out = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)
        probs = getattr(raw, "probs", None)
        if probs is not None:
            m = out.copy()
            m[probs[2] >= self.tape_thr] = (40, 220, 40)
            m[probs[3] >= self.base_thr] = (220, 200, 30)
            out = cv2.addWeighted(out, 0.72, m, 0.28, 0)
        for u, v in getattr(raw, "pix", np.zeros((0, 2))).astype(int)[::2]:
            cv2.circle(out, (int(u), int(v)), 1, (0, 255, 0), -1)
        for u, v in getattr(raw, "epix", np.zeros((0, 2))).astype(int):
            cv2.circle(out, (int(u), int(v)), 1, (255, 0, 255), -1)
        bpix = getattr(raw, "bpix", None)
        if bpix is not None and len(bpix):
            for u, v in bpix.astype(int)[::2]:
                cv2.circle(out, (int(u), int(v)), 1, (255, 230, 0), -1)
        cpix = getattr(raw, "cpix", None)
        if cpix is not None and len(cpix):
            for u, v in cpix.astype(int):
                cv2.circle(out, (int(u), int(v)), 4, (0, 255, 255), 2)
        if info:
            fps = 1000.0 / max(info.get("total_ms", 1.0), 1e-3)
            txt = f"{info['backend']}  {info.get('infer_ms', 0):.1f} ms  ({fps:.0f} FPS)  tape {info['n_tape']}"
            cv2.putText(out, txt, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(out, txt, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (20, 20, 20), 1, cv2.LINE_AA)
        return out


def floor_grid_ok(cam: CameraModel) -> float:
    """Fraction of the image that sees floor within 1.2 m (FoV sanity for a mount pitch)."""
    proj = FloorProjector(cam)
    vv, uu = np.mgrid[0:cam.height:8, 0:cam.width:8]
    _, ok, rg = proj.project(uu.ravel().astype(float), vv.ravel().astype(float), 0.0, 0.0)
    return float(np.mean(ok & (rg < 1.2)))
