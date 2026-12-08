"""Lightweight Jetson-Orin-Nano-ready AI segmentation detector for black floor tape
and green tree bases, paired with sub-pixel geometric extraction for the EKF.

Classes:
  0: background (venue floor, pools, boxes, tree trunk/canopy, spectators)
  1: white canvas
  2: black floor tape
  3: tree base
"""
from __future__ import annotations

import math
from pathlib import Path
import time

import cv2
import numpy as np

from .vision import FloorProjector, TapeDetection, _dp_split, _fit_line, _runs, rot_pitch_roll

from .ai_constants import (NUM_CLASSES, CLS_BG, CLS_CANVAS, CLS_TAPE, CLS_BASE,  # noqa: F401
                           PAD_TOP, PAD_BOT, INPUT_H, INPUT_W)



def _scan_prob(p_tape: np.ndarray, p_canvas: np.ndarray, mask: np.ndarray,
               thr: float = 0.5, max_len: int = 45):
    """Find dark-tape runs from AI probability map with sub-pixel 0.5-crossing edges."""
    H, W = p_tape.shape
    rs, cs, ce = _runs(mask)
    ok = ((ce - cs) <= max_len) & (cs >= 1) & (ce <= W - 1)
    rs, cs, ce = rs[ok], cs[ok], ce[ok]
    if rs.size == 0:
        z = np.zeros(0, dtype=float)
        zb = np.zeros(0, dtype=bool)
        return z, z, z, zb, zb

    # Canvas support on either side (check 1..2 px outside run for robustness near edges)
    cs_l2 = np.maximum(cs - 2, 0)
    ce_r2 = np.minimum(ce + 1, W - 1)
    lb = (p_canvas[rs, cs - 1] >= 0.30) | (p_canvas[rs, cs_l2] >= 0.45)
    rb = (p_canvas[rs, ce] >= 0.30) | (p_canvas[rs, ce_r2] >= 0.45)

    # Sub-pixel linear interpolation of p_tape == thr across the left and right transitions
    pl_out, pl_in = p_tape[rs, cs - 1], p_tape[rs, cs]
    pr_in, pr_out = p_tape[rs, ce - 1], p_tape[rs, ce]
    el = (cs - 1) + np.clip((thr - pl_out) / np.maximum(pl_in - pl_out, 1e-3), 0.0, 1.0)
    er = (ce - 1) + np.clip((pr_in - thr) / np.maximum(pr_in - pr_out, 1e-3), 0.0, 1.0)
    return rs.astype(float), el, er, lb, rb


def detect_tape_from_probs(probs: np.ndarray, proj: FloorProjector, pitch: float, roll: float,
                           max_points: int = 700, max_range: float = 3.0,
                           tape_thr: float = 0.45, rng=None) -> TapeDetection:
    p_canvas = probs[CLS_CANVAS]
    p_tape = probs[CLS_TAPE]
    mask = p_tape >= tape_thr

    r1, l1, e1, lb1, rb1 = _scan_prob(p_tape, p_canvas, mask, thr=tape_thr)
    c2, t2, b2, tb2, bb2 = _scan_prob(p_tape.T, p_canvas.T, mask.T, thr=tape_thr)

    ua = np.concatenate([l1, c2]); va = np.concatenate([r1, t2])
    ub = np.concatenate([e1, c2]); vb = np.concatenate([r1, b2])
    A = np.concatenate([lb1, tb2]); B = np.concatenate([rb1, bb2])
    if ua.size == 0:
        return TapeDetection.empty()
    if rng is None:
        rng = np.random.default_rng(0)
    if ua.size > 8 * max_points:
        k = rng.choice(ua.size, 8 * max_points, replace=False)
        ua, va, ub, vb, A, B = ua[k], va[k], ub[k], vb[k], A[k], B[k]

    pa, oka, ra = proj.project(ua, va, pitch, roll)
    pb, okb, rb_ = proj.project(ub, vb, pitch, roll)
    width = np.linalg.norm(pa - pb, axis=1)
    rngm = np.minimum(np.nan_to_num(ra, nan=99), np.nan_to_num(rb_, nan=99))
    base = oka & okb & (rngm < max_range)

    def _sigma(r):
        return 0.002 + (r ** 2 / proj.p_c[2]) * (0.45 / proj.cam.f)

    two = base & (A | B) & (width > 0.008) & (width < 0.06)
    pts = (pa[two] + pb[two]) / 2
    pix = np.stack([(ua[two] + ub[two]) / 2, (va[two] + vb[two]) / 2], 1)
    sig = _sigma(rngm[two])

    z2, z1 = np.zeros((0, 2)), np.zeros(0)
    if len(pts) > max_points:
        k = rng.choice(len(pts), max_points, replace=False)
        pts, sig, pix = pts[k], sig[k], pix[k]
    return TapeDetection(pts, sig, pix, z2, z1, z2)


def detect_base_from_probs(probs: np.ndarray, proj: FloorProjector, pitch: float, roll: float,
                           max_range: float = 1.2, base_thr: float = 0.50):
    """Extract tree-base floor contact line + front corners from AI class probabilities.
    Returns (pts, sig, cpts, csig, bpix, cpix)."""
    p_base = probs[CLS_BASE]
    p_canvas = probs[CLS_CANVAS]
    base = p_base >= base_thr
    canvas = p_canvas >= 0.30
    H, W = base.shape
    E2, E1 = np.zeros((0, 2)), np.zeros(0)
    empty = (E2, E1, E2, E1, E2, E2)

    # Direct transition or 1-px antialiased transition
    trans = (base[:-1] & canvas[1:])
    if H > 2:
        trans[:-1] |= (base[:-2] & (~base[1:-1]) & canvas[2:])
    has = trans.any(axis=0)
    if has.sum() < 8:
        return empty

    u = np.nonzero(has)[0].astype(float)
    v_int = (H - 2 - np.argmax(trans[::-1], axis=0))[has]
    # Sub-pixel refinement along each column using p_base crossing 0.5
    p0 = p_base[v_int, u.astype(int)]
    p1 = p_base[np.minimum(v_int + 1, H - 1), u.astype(int)]
    frac = np.clip((p0 - base_thr) / np.maximum(p0 - p1, 1e-3), 0.0, 1.0)
    v = v_int.astype(float) + frac

    down = proj.R_rc.T @ (rot_pitch_roll(pitch, roll).T @ np.array([0.0, 0.0, -1.0]))
    c = proj.cam
    vp = (np.array([c.f * down[0] / -down[2] + c.width / 2 - 0.5,
                    -c.f * down[1] / -down[2] + c.height / 2 - 0.5])
          if down[2] < -1e-6 else None)

    brk = np.nonzero((np.abs(np.diff(v)) > 3.5) | (np.diff(u) > 2))[0] + 1
    lines, corners = [], []
    for seg in np.split(np.arange(len(u)), brk):
        if len(seg) < 6:
            continue
        us, vs = u[seg], v[seg]
        cuts = _dp_split(us, vs, 1.5)
        pieces = []
        for a, bb in zip(cuts[:-1], cuts[1:]):
            idx = np.arange(a, bb + 1)
            if len(idx) < 5:
                pieces.append(None)
                continue
            p0_, dvec = _fit_line(us[idx], vs[idx])
            vert = False
            if vp is not None:
                to = vp - p0_
                vert = abs(dvec[0] * to[1] - dvec[1] * to[0]) / (np.linalg.norm(to) + 1e-9) < math.sin(math.radians(5))
            pieces.append((idx, p0_, dvec, vert))
        for i, pc in enumerate(pieces):
            if pc is None or pc[3]:
                continue
            idx = pc[0][1:-1] if len(pc[0]) > 6 else pc[0]
            lines.append((us[idx], vs[idx]))
            for j in (i - 1, i + 1):
                if 0 <= j < len(pieces) and pieces[j] is not None and pieces[j][3]:
                    q0, e = pieces[j][1], pieces[j][2]
                    d1 = pc[2]
                    A = np.array([[d1[0], -e[0]], [d1[1], -e[1]]])
                    if abs(np.linalg.det(A)) < 0.05:
                        continue
                    s_, _ = np.linalg.solve(A, q0 - pc[1])
                    corners.append(pc[1] + s_ * d1)
    if not lines:
        return empty

    lu = np.concatenate([a for a, _ in lines])
    lv = np.concatenate([b for _, b in lines])
    pts, ok, rng = proj.project(lu, lv, pitch, roll)
    ok &= rng < max_range
    sig = 0.0015 + (np.nan_to_num(rng, nan=9) ** 2 / proj.p_c[2]) * (0.55 / proj.cam.f)
    bpix = np.stack([lu[ok], lv[ok]], 1)

    if corners:
        C = np.array(corners)
        cp, cok, crng = proj.project(C[:, 0], C[:, 1], pitch, roll)
        cok &= crng < max_range
        csig = 0.002 + (np.nan_to_num(crng, nan=9) ** 2 / proj.p_c[2]) * (0.75 / proj.cam.f)
        cp, csig, cpix = cp[cok], csig[cok], C[cok]
    else:
        cp, csig, cpix = E2, E1, E2
    return pts[ok], sig[ok], cp, csig, bpix, cpix


def _softmax0(logits: np.ndarray) -> np.ndarray:
    m = logits.max(axis=0, keepdims=True)
    e = np.exp(logits - m)
    return e / e.sum(axis=0, keepdims=True)


class _OnnxBackend:
    """ONNX Runtime. With prefer_trt the TensorRT execution provider (FP16, engine cache) is
    tried first - on a JetPack 6 Orin Nano that is the fastest path that needs no extra code."""

    def __init__(self, path: Path, prefer_trt: bool = False, fp16: bool = True, cache_dir: str | None = None):
        import contextlib
        import io
        import onnxruntime as ort
        avail = ort.get_available_providers()
        candidates = []
        if prefer_trt and "TensorrtExecutionProvider" in avail:
            opts = {"trt_fp16_enable": bool(fp16), "trt_engine_cache_enable": True,
                    "trt_engine_cache_path": cache_dir or str(path.parent)}
            candidates.append(("TensorrtExecutionProvider", opts))
        if "CUDAExecutionProvider" in avail:
            candidates.append("CUDAExecutionProvider")
        # A provider can be "available" in the wheel but miss its CUDA / TensorRT libraries on
        # this machine: probe each one quietly and keep the first that really loads.
        self.sess = None
        ort.set_default_logger_severity(4)
        try:
            for prov in candidates:
                name = prov[0] if isinstance(prov, tuple) else prov
                try:
                    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                        sess = ort.InferenceSession(str(path), providers=[prov, "CPUExecutionProvider"])
                except Exception:  # noqa: BLE001
                    continue
                if sess.get_providers()[0] == name:
                    self.sess = sess
                    break
        finally:
            ort.set_default_logger_severity(2)
        if self.sess is None:
            self.sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        self.in_name = self.sess.get_inputs()[0].name
        self.name = "onnx-" + self.sess.get_providers()[0].replace("ExecutionProvider", "").lower()

    def __call__(self, x: np.ndarray) -> np.ndarray:
        return self.sess.run(None, {self.in_name: x})[0][0]


class _TensorRTBackend:
    """Native TensorRT engine (.engine/.plan built with tools/build_trt_engine.sh, FP16).
    Device buffers come from torch (always present on JetPack images)."""

    def __init__(self, path: Path):
        import tensorrt as trt
        import torch
        self.torch = torch
        logger = trt.Logger(trt.Logger.WARNING)
        with open(path, "rb") as f, trt.Runtime(logger) as rt:
            self.engine = rt.deserialize_cuda_engine(f.read())
        self.ctx = self.engine.create_execution_context()
        names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        self.in_name = next(n for n in names if self.engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT)
        self.out_name = next(n for n in names if self.engine.get_tensor_mode(n) == trt.TensorIOMode.OUTPUT)
        dt = {trt.float16: torch.float16, trt.float32: torch.float32}
        self.in_dtype = dt[self.engine.get_tensor_dtype(self.in_name)]
        out_shape = tuple(self.engine.get_tensor_shape(self.out_name))
        self.out = torch.empty(out_shape, dtype=dt[self.engine.get_tensor_dtype(self.out_name)], device="cuda")
        self.stream = torch.cuda.Stream()
        self.name = "tensorrt-fp16" if self.in_dtype == torch.float16 else "tensorrt"

    def __call__(self, x: np.ndarray) -> np.ndarray:
        t = self.torch.from_numpy(x).to("cuda", dtype=self.in_dtype, non_blocking=True)
        self.ctx.set_tensor_address(self.in_name, t.data_ptr())
        self.ctx.set_tensor_address(self.out_name, self.out.data_ptr())
        self.ctx.execute_async_v3(self.stream.cuda_stream)
        self.stream.synchronize()
        return self.out[0].float().cpu().numpy()


class _TorchBackend:
    def __init__(self, path: Path, fp16: bool = True):
        import torch
        from .ai_model import TinyFieldSegNet
        self.torch = torch
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.fp16 = fp16 and self.device.type == "cuda"
        self.model = TinyFieldSegNet().to(self.device)
        ckpt = torch.load(str(path), map_location=self.device, weights_only=True)
        state = ckpt["model"] if isinstance(ckpt, dict) and "model" in ckpt else ckpt
        self.model.load_state_dict(state)
        self.model.eval()
        if self.fp16:
            self.model.half()
        self.name = "torch-cuda-fp16" if self.fp16 else f"torch-{self.device.type}"

    def __call__(self, x: np.ndarray) -> np.ndarray:
        with self.torch.no_grad():
            t = self.torch.from_numpy(x).to(self.device, non_blocking=True)
            if self.fp16:
                t = t.half()
            return self.model(t)[0].float().cpu().numpy()


BACKENDS = ("auto", "tensorrt", "onnx", "torch")


def default_weights(backend: str = "onnx") -> Path:
    w = Path(__file__).resolve().parent / "weights"
    return w / ("field_seg.pt" if backend == "torch" else "field_seg.onnx")


class AIFieldDetector:
    """TinyFieldSegNet inference with a selectable backend:

    - ``tensorrt``: native TRT engine if ``weights_path`` is an .engine/.plan, otherwise
      ONNX Runtime with the TensorRT execution provider (FP16);
    - ``onnx``: ONNX Runtime (CUDA if available, else CPU) - the Docker/CI default;
    - ``torch``: PyTorch .pt state dict (CUDA FP16 when available);
    - ``auto``: tensorrt -> onnx (GPU) -> torch (CUDA) -> onnx CPU, first GPU path that loads.
    """

    def __init__(self, weights_path: str | Path | None = None, use_onnx: bool = False, fp16: bool = True,
                 backend: str | None = None):
        if backend is None:
            onnx_file = weights_path is not None and Path(weights_path).suffix.lower() == ".onnx"
            backend = "onnx" if (use_onnx or onnx_file) else "torch"
        if backend not in BACKENDS:
            raise ValueError(f"backend must be one of {BACKENDS}")
        errors = []
        order = ["tensorrt", "onnx", "torch"] if backend == "auto" else [backend]
        self.impl = None
        cpu_fallback = None
        for b in order:
            try:
                impl = self._make(b, weights_path, fp16)
            except Exception as e:  # noqa: BLE001 - try the next backend
                errors.append(f"{b}: {e}")
                continue
            if backend == "auto" and impl.name.endswith("cpu") and b != order[-1]:
                cpu_fallback = cpu_fallback or impl      # keep looking for a GPU path
                continue
            self.impl = impl
            break
        if self.impl is None or (self.impl.name.endswith("cpu") and cpu_fallback is not None):
            self.impl = cpu_fallback or self.impl
        if self.impl is None:
            raise RuntimeError("no AI backend could be loaded: " + "; ".join(errors))
        self.backend = self.impl.name
        self.load_errors = errors
        self.predict_probs(np.zeros((376, 672, 3), np.uint8))       # warm-up

    @staticmethod
    def _make(b, weights_path, fp16):
        p = Path(weights_path) if weights_path else None
        suf = p.suffix.lower() if p is not None else ""
        if b == "tensorrt":
            if suf in (".engine", ".plan"):
                return _TensorRTBackend(p)
            impl = _OnnxBackend(p if suf == ".onnx" else default_weights("onnx"), prefer_trt=True, fp16=fp16)
            if "tensorrt" not in impl.name:
                raise RuntimeError("TensorRT execution provider not available")
            return impl
        if b == "onnx":
            return _OnnxBackend(p if suf == ".onnx" else default_weights("onnx"))
        return _TorchBackend(p if suf == ".pt" else default_weights("torch"), fp16)

    def _preprocess(self, img_rgb: np.ndarray) -> np.ndarray:
        H, W = img_rgb.shape[:2]
        if (H, W) != (376, 672):
            img_rgb = cv2.resize(img_rgb, (672, 376), interpolation=cv2.INTER_LINEAR)
        padded = cv2.copyMakeBorder(img_rgb, PAD_TOP, PAD_BOT, 0, 0, cv2.BORDER_REPLICATE)
        x = padded.astype(np.float32) * (1.0 / 255.0)
        return np.ascontiguousarray(np.transpose(x, (2, 0, 1))[None, ...])

    def predict_probs(self, img_rgb: np.ndarray):
        orig_h, orig_w = img_rgb.shape[:2]
        x_np = self._preprocess(img_rgb)
        t0 = time.perf_counter()
        logits = self.impl(x_np)[:, PAD_TOP:PAD_TOP + 376, :]
        probs = _softmax0(logits.astype(np.float32))
        infer_ms = (time.perf_counter() - t0) * 1000.0
        if (orig_h, orig_w) != (376, 672):
            probs = np.stack([cv2.resize(probs[c], (orig_w, orig_h), interpolation=cv2.INTER_LINEAR)
                              for c in range(NUM_CLASSES)], axis=0)
        return probs, infer_ms

    def detect(self, img_rgb: np.ndarray, proj: FloorProjector, pitch: float, roll: float,
               max_points: int = 700, max_range: float = 3.0, rng=None, use_base: bool = True,
               tape_thr: float | None = None, base_thr: float | None = None):
        probs, infer_ms = self.predict_probs(img_rgb)
        kw = {} if tape_thr is None else {"tape_thr": tape_thr}
        det = detect_tape_from_probs(probs, proj, pitch, roll, max_points=max_points,
                                     max_range=max_range, rng=rng, **kw)
        z2, z1 = np.zeros((0, 2)), np.zeros(0)
        if use_base:
            kb = {} if base_thr is None else {"base_thr": base_thr}
            det.bpts, det.bsig, det.cpts, det.csig, det.bpix, det.cpix = detect_base_from_probs(
                probs, proj, pitch, roll, **kb)
        else:
            det.bpts, det.bsig, det.cpts, det.csig, det.bpix, det.cpix = z2, z1, z2, z1, z2, z2
        det.probs = probs
        det.infer_ms = infer_ms
        return det
