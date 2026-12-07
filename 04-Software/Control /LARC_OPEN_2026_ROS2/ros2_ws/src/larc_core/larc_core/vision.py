"""Tape detection + floor projection. Simulator-independent: give it an RGB image,
the camera model and the IMU's roll/pitch, get tape-centre points on the floor
in the robot's yaw frame (x forward, y left, origin at the robot centre)."""
from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraModel:
    width: int = 672            # ZED 2 VGA per eye; HD720 = 1280 x 720
    height: int = 376
    fovy_deg: float = 70.0
    x: float = 0.19             # lens position in the robot frame (m)
    y: float = 0.06             # left eye
    z: float = 0.35
    pitch_deg: float = 25.0     # tilt down
    baseline: float = 0.12
    yaw_deg: float = 0.0        # mount yaw: 0 = looks forward (+x), 180 = looks backward (-x)

    @property
    def f(self):
        return (self.height / 2) / math.tan(math.radians(self.fovy_deg) / 2)

    def R_robot_cam(self, pitch_err=0.0, yaw_err=0.0):
        """Columns = camera axes (x right, y up, z back) in the robot frame."""
        th = math.radians(self.pitch_deg) + pitch_err
        s, c = math.sin(th), math.cos(th)
        R = np.array([[0.0, s, -c],
                      [-1.0, 0.0, 0.0],
                      [0.0, c, s]])
        yaw = math.radians(self.yaw_deg) + yaw_err
        if yaw:
            cy, sy = math.cos(yaw), math.sin(yaw)
            R = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ R
        return R


def zed_left_lens(x: float, y: float, z: float, yaw_deg: float = 0.0, baseline: float = 0.12):
    """ZED centre (midway between the lenses) in base_link -> the LEFT lens, the origin of the left
    image. The left lens sits baseline/2 to the camera's left, so with the camera turned round
    (yaw 180) it is on the robot's right."""
    a = math.radians(yaw_deg)
    return x - math.sin(a) * baseline / 2, y + math.cos(a) * baseline / 2, z


def zed_camera(x: float, y: float, z: float, pitch_deg: float, yaw_deg: float = 0.0, **kw) -> "CameraModel":
    """CameraModel of the ZED left image from the camera CENTRE pose (what robot.yaml and the
    ZED position calibration store)."""
    b = kw.get("baseline", 0.12)
    lx, ly, lz = zed_left_lens(x, y, z, yaw_deg, b)
    return CameraModel(x=lx, y=ly, z=lz, pitch_deg=pitch_deg, yaw_deg=yaw_deg, **kw)


def rot_pitch_roll(pitch, roll):
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Ry @ Rx


class FloorProjector:
    def __init__(self, cam: CameraModel, extr_pitch_err=0.0, extr_yaw_err=0.0, height_err=0.0):
        """*_err: residual extrinsic calibration error (what the robot BELIEVES differs from truth)."""
        self.cam = cam
        self.R_rc = cam.R_robot_cam(extr_pitch_err, extr_yaw_err)
        self.p_c = np.array([cam.x, cam.y, cam.z + height_err])

    def rays(self, u, v):
        c = self.cam
        xc = (u + 0.5 - c.width / 2) / c.f
        yc = -(v + 0.5 - c.height / 2) / c.f
        d = np.stack([xc, yc, -np.ones_like(xc)], axis=-1)
        return d @ self.R_rc.T

    def project(self, u, v, pitch, roll):
        """Pixel -> floor point in the yaw frame. Returns (pts Nx2, valid mask, range)."""
        R = rot_pitch_roll(pitch, roll)
        d = self.rays(u, v) @ R.T
        o = R @ self.p_c
        dz = d[:, 2]
        valid = dz < -1e-3
        t = np.where(valid, -o[2] / np.where(valid, dz, -1.0), np.nan)
        pts = o[:2] + t[:, None] * d[:, :2]
        rng = t * np.linalg.norm(d, axis=1)
        return pts, valid, rng


@dataclass
class TapeDetection:
    pts: np.ndarray          # Nx2 tape CENTRE points (bright canvas on both sides)
    sigma: np.ndarray
    pix: np.ndarray          # Nx2 (u, v) for drawing
    epts: np.ndarray         # Mx2 tape EDGE points (bright on one side only: perimeter tape
    esigma: np.ndarray       #     next to the venue floor) -> matched to the perimeter inner edges
    epix: np.ndarray

    @staticmethod
    def empty():
        z2, z1 = np.zeros((0, 2)), np.zeros(0)
        return TapeDetection(z2, z1, z2, z2, z1, z2)


def _runs(mask):
    """Runs of True along axis 1. Returns rows, start col, end col (exclusive)."""
    p = np.pad(mask, ((0, 0), (1, 1))).astype(np.int8)
    d = np.diff(p, axis=1)
    rs, cs = np.nonzero(d == 1)
    _, ce = np.nonzero(d == -1)
    return rs, cs, ce


def _scan(gray, bg, dark, max_len=45):
    """Dark runs along rows with sub-pixel edges. Returns per run:
    row, left edge, right edge, left-bright, right-bright (edges in pixel-centre units)."""
    H, W = gray.shape
    rs, cs, ce = _runs(dark)
    ok = ((ce - cs) <= max_len) & (cs >= 1) & (ce <= W - 1)
    rs, cs, ce = rs[ok], cs[ok], ce[ok]
    gl, gr = gray[rs, cs - 1], gray[rs, ce]              # neighbours outside the run
    g0, g1 = gray[rs, cs], gray[rs, ce - 1]              # first / last dark pixel
    gmid = gray[rs, (cs + ce - 1) // 2]
    b = bg[rs, (cs + ce - 1) // 2]
    lb, rb = gl >= 0.72 * b, gr >= 0.72 * b
    Tl, Tr = (gl + gmid) / 2, (gr + gmid) / 2
    el = (cs - 1) + np.clip((gl - Tl) / np.maximum(gl - g0, 1e-3), 0, 1)
    er = (ce - 1) + np.clip((Tr - g1) / np.maximum(gr - g1, 1e-3), 0, 1)
    return rs.astype(float), el, er, lb, rb


def detect_tape(img_rgb, proj: FloorProjector, pitch, roll, max_points=700,
                max_range=3.0, rng=None) -> TapeDetection:
    img = img_rgb.astype(np.int16)
    gray = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)
    chroma = img.max(axis=2) - img.min(axis=2)
    bg = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (25, 25)))
    # tape: much darker than the local canvas AND colourless (rejects green trees, red/blue boxes)
    dark = (gray < 0.35 * bg) & (bg > 70) & (chroma < 40)

    r1, l1, e1, lb1, rb1 = _scan(gray, bg, dark)              # horizontal runs
    c2, t2, b2, tb2, bb2 = _scan(gray.T, bg.T, dark.T)        # vertical runs
    # (u, v) of both edges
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
        # ~0.4 px edge noise -> floor error grows with range^2 / camera height
        return 0.002 + (r ** 2 / proj.p_c[2]) * (0.4 / proj.cam.f)

    # With the strict darkness threshold a run is exactly the black tape even when one
    # side is the darker venue floor or a shadow, so its midpoint is the tape centre.
    # Require bright canvas on at least one side to reject dark objects.
    two = base & (A | B) & (width > 0.008) & (width < 0.06)
    pts = (pa[two] + pb[two]) / 2
    pix = np.stack([(ua[two] + ub[two]) / 2, (va[two] + vb[two]) / 2], 1)
    sig = _sigma(rngm[two])
    one = np.zeros_like(base)          # edge-only path kept for experiments, unused
    ep = np.where(A[one, None], pa[one], pb[one])
    epix = np.where(A[one, None], np.stack([ua[one], va[one]], 1), np.stack([ub[one], vb[one]], 1))
    esig = _sigma(rngm[one])

    def _cap(p, s, x, n):
        if len(p) > n:
            k = rng.choice(len(p), n, replace=False)
            return p[k], s[k], x[k]
        return p, s, x

    pts, sig, pix = _cap(pts, sig, pix, max_points)
    ep, esig, epix = _cap(ep, esig, epix, max_points // 3)
    return TapeDetection(pts, sig, pix, ep, esig, epix)


def _dp_split(u, v, tol):
    """Douglas-Peucker: indices splitting the polyline (u, v) into straight pieces."""
    out, stack = [0, len(u) - 1], [(0, len(u) - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        du, dv = u[b] - u[a], v[b] - v[a]
        n = math.hypot(du, dv) or 1.0
        d = np.abs(du * (v[a + 1:b] - v[a]) - dv * (u[a + 1:b] - u[a])) / n
        k = int(np.argmax(d))
        if d[k] > tol:
            m = a + 1 + k
            out.append(m)
            stack += [(a, m), (m, b)]
    return sorted(set(out))


def _fit_line(u, v):
    """Total-least-squares image line: point, unit direction."""
    P = np.stack([u, v], 1)
    c = P.mean(0)
    _, _, Vt = np.linalg.svd(P - c, full_matrices=False)
    return c, Vt[0]


def detect_base_contact(img_rgb, proj: FloorProjector, pitch, roll, max_range=1.2):
    """Tree bases (green, standing on the canvas). The lowest green-above-canvas boundary in
    each column is either the base's floor-contact line (on the floor, so it projects like
    tape) or one of its vertical side edges (not on the floor). Vertical edges point at the
    vanishing point of the world vertical, which separates them; where a side edge meets the
    contact line is a front corner of the base, i.e. a y reference.
    Returns (line pts, sigma, corner pts, sigma) in the yaw frame."""
    img = img_rgb.astype(np.int16)
    r, g, b = img[..., 0], img[..., 1], img[..., 2]
    green = (g > 1.3 * r) & (g > 1.3 * b) & (g > 50)
    canvas = (np.abs(r - g) < 25) & (np.abs(g - b) < 25) & (g > 90)
    H, W = green.shape
    E = np.zeros((0, 2)), np.zeros(0)
    empty = (E[0], E[1], E[0], E[1])
    trans = green[:-1] & canvas[1:]
    has = trans.any(axis=0)
    if has.sum() < 8:
        return empty
    u = np.nonzero(has)[0].astype(float)
    v = (H - 2 - np.argmax(trans[::-1], axis=0))[has].astype(float) + 0.5   # boundary row
    # vanishing point of the world vertical
    down = proj.R_rc.T @ (rot_pitch_roll(pitch, roll).T @ np.array([0.0, 0.0, -1.0]))
    c = proj.cam
    vp = np.array([c.f * down[0] / -down[2] + c.width / 2 - 0.5, -c.f * down[1] / -down[2] + c.height / 2 - 0.5])         if down[2] < -1e-6 else None
    brk = np.nonzero((np.abs(np.diff(v)) > 3) | (np.diff(u) > 1))[0] + 1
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
            p0, dvec = _fit_line(us[idx], vs[idx])
            vert = False
            if vp is not None:
                to = vp - p0
                vert = abs(dvec[0] * to[1] - dvec[1] * to[0]) / (np.linalg.norm(to) + 1e-9) < math.sin(math.radians(4))
            pieces.append((idx, p0, dvec, vert))
        for i, pc in enumerate(pieces):
            if pc is None or pc[3]:
                continue
            idx = pc[0][1:-1] if len(pc[0]) > 6 else pc[0]          # drop the joints
            lines.append((us[idx], vs[idx]))
            for j in (i - 1, i + 1):                                  # contact piece meets a side edge
                if 0 <= j < len(pieces) and pieces[j] is not None and pieces[j][3]:
                    _, q0, e = pc[1], pieces[j][1], pieces[j][2]
                    d1 = pc[2]
                    A = np.array([[d1[0], -e[0]], [d1[1], -e[1]]])
                    if abs(np.linalg.det(A)) < 0.05:
                        continue
                    s_, _ = np.linalg.solve(A, q0 - pc[1])
                    corners.append(pc[1] + s_ * d1)
    if not lines:
        return empty
    lu = np.concatenate([a for a, _ in lines]); lv = np.concatenate([b for _, b in lines])
    pts, ok, rng = proj.project(lu, lv, pitch, roll)
    ok &= rng < max_range
    sig = 0.0015 + (np.nan_to_num(rng, nan=9) ** 2 / proj.p_c[2]) * (0.5 / proj.cam.f)
    if corners:
        C = np.array(corners)
        cp, cok, crng = proj.project(C[:, 0], C[:, 1], pitch, roll)
        cok &= crng < max_range
        csig = 0.002 + (np.nan_to_num(crng, nan=9) ** 2 / proj.p_c[2]) * (0.7 / proj.cam.f)
        cp, csig = cp[cok], csig[cok]
    else:
        cp, csig = E
    return pts[ok], sig[ok], cp, csig
