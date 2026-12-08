"""Localization: EKF on (x, y, yaw) with wheel odometry + gyro prediction and
line-map corrections (iterated EKF update against the known tape map), plus
local ToF fixes against the tree base. Simulator-independent."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def se2_compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def se2_between(a, b):
    """a^-1 * b"""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


class LineMap:
    """Axis-aligned tape centre lines on a 5 mm grid: nearest segment + distance."""

    def __init__(self, segments, x_range=(-0.6, 3.6), y_range=(-0.6, 4.2), res=0.005, junction=0.04):
        self.segs = segments
        self.res = res
        self.x0, self.y0 = x_range[0], y_range[0]
        xs = np.arange(x_range[0], x_range[1], res)
        ys = np.arange(y_range[0], y_range[1], res)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        best = np.full(X.shape, np.inf)
        second = np.full(X.shape, np.inf)
        idx = np.zeros(X.shape, dtype=np.int16)
        for i, (kind, c, a, b) in enumerate(segments):
            if kind == "v":
                along = np.clip(Y, a, b)
                d = np.hypot(X - c, Y - along)
            else:
                along = np.clip(X, a, b)
                d = np.hypot(Y - c, X - along)
            m = d < best
            second = np.where(m, best, np.minimum(second, d))
            best[m], idx[m] = d[m], i
        self.dist, self.idx = best.astype(np.float32), idx
        # Near a junction a point is close to two segments; whichever wins, its residual says
        # little and a pose bias drags more points into the junction where they 'confirm' it
        # (seen: divider ends meeting the far perimeter fed a false x fix). Ignore those cells.
        self.amb = second < junction
        self.kind = np.array([1 if s[0] == "v" else 0 for s in segments])
        self.c = np.array([s[1] for s in segments])
        self.a = np.array([s[2] for s in segments])
        self.b = np.array([s[3] for s in segments])

    def _ij(self, wx, wy):
        i = np.clip(((wx - self.x0) / self.res).round().astype(int), 0, self.idx.shape[0] - 1)
        j = np.clip(((wy - self.y0) / self.res).round().astype(int), 0, self.idx.shape[1] - 1)
        return i, j

    def lookup(self, wx, wy):
        i, j = self._ij(wx, wy)
        return self.idx[i, j], self.dist[i, j]

    def ambiguous(self, wx, wy):
        i, j = self._ij(wx, wy)
        return self.amb[i, j]


@dataclass
class MatchResult:
    pose: np.ndarray
    cov: np.ndarray
    n_in: int
    frac_in: float
    rms_in: float
    ok: bool
    frac_all: float = 0.0      # inliers / (points on the field + points that land well OUTSIDE it)
    nuis: np.ndarray = None    # camera roll, pitch, height corrections (posterior mean)
    nuis_cov: np.ndarray = None


def tilt_jacobian(pts, cam):
    """d(floor point)/d(roll, pitch, height) for points projected from a camera at
    cam = (x, y, h) in the robot yaw frame. A 0.15 deg pitch error moves a point at 1.6 m
    by ~2 cm radially - far tape is only as good as the tilt estimate, so the matcher
    carries tilt as a nuisance instead of trusting far points."""
    cx, cy, h = cam
    dx, dy = pts[:, 0] - cx, pts[:, 1] - cy
    G = np.empty((len(pts), 2, 3))
    G[:, 0, 0], G[:, 1, 0] = dx * dy / h, h + dy * dy / h          # roll
    G[:, 0, 1], G[:, 1, 1] = -(h + dx * dx / h), -dx * dy / h      # pitch
    G[:, 0, 2], G[:, 1, 2] = dx / h, dy / h                        # height
    return G


def _residuals(lm, pts, x, field):
    px, py = pts[:, 0], pts[:, 1]
    c, s = math.cos(x[2]), math.sin(x[2])
    wx = x[0] + c * px - s * py
    wy = x[1] + s * px + c * py
    inside = (wx > -0.03) & (wx < field[0] + 0.03) & (wy > -0.03) & (wy < field[1] + 0.03)
    inside &= ~lm.ambiguous(wx, wy)
    seg, dist = lm.lookup(wx, wy)
    vert = lm.kind[seg] == 1
    r = np.where(vert, wx - lm.c[seg], wy - lm.c[seg])
    along = np.where(vert, wy, wx)
    over = np.clip(along, lm.a[seg], lm.b[seg]) - along
    J = np.where(vert[:, None],
                 np.stack([np.ones_like(px), np.zeros_like(px), -s * px - c * py], 1),
                 np.stack([np.zeros_like(px), np.ones_like(px), c * px - s * py], 1))
    return r, J, inside, dist, over


def match_lines(sets, mu, P=None, iters=10, huber=0.015, gate=0.10, n_eff=40, field=(3.0, 3.6),
                nuis=None):
    """Iterated-EKF / MAP fit of the robot pose so detected tape points fall on the map.
    sets: list of (LineMap, pts Nx2, sigma N). With P=None it is an unconstrained fit
    (initialisation). nuis = dict(cam=(x, y, h), mean=3, cov=3x3) adds camera roll / pitch /
    height corrections as jointly estimated nuisance parameters (prior = filter's tilt bias
    + per-frame IMU noise); the returned pose cov is then the marginal."""
    k = 3 if nuis is not None else 0
    n = 3 + k
    x = np.zeros(n)
    x[:3] = mu
    prior = np.zeros(n)
    prior[:3] = mu
    Pinv = np.zeros((n, n))
    Pinv[:3, :3] = np.linalg.inv(P) if P is not None else np.diag([1e-4, 1e-4, 1e-4])
    if k:
        x[3:] = prior[3:] = nuis["mean"]
        Pinv[3:, 3:] = np.linalg.inv(nuis["cov"])
        Gs = [tilt_jacobian(pts, nuis["cam"]) if len(pts) else None for _, pts, _ in sets]
    else:
        Gs = [None] * len(sets)

    def resid(i, lm, pts, x):
        G = Gs[i]
        p = pts + G @ x[3:] if G is not None else pts
        r, J, inside, dist, over = _residuals(lm, p, x[:3], field)
        if G is not None:
            c, s = math.cos(x[2]), math.sin(x[2])
            vert = J[:, 0] > 0.5
            nr = np.where(vert[:, None], np.array([c, -s]), np.array([s, c]))   # line normal, robot frame
            J = np.hstack([J, np.einsum("ni,nij->nj", nr, G)])
        return r, J, inside, dist, over, p

    H = Pinv
    for _ in range(iters):
        Hd, gd = np.zeros((n, n)), np.zeros(n)
        n_use_tot = 0
        parts = []
        for i, (lm, pts, sigma) in enumerate(sets):
            if len(pts) == 0:
                continue
            r, J, inside, dist, over, _ = resid(i, lm, pts, x)
            ar = np.abs(r)
            use = inside & (dist < gate) & (np.abs(over) < 0.02)
            wh = np.where(ar < huber, 1.0, huber / np.maximum(ar, 1e-9))
            w = np.where(use, wh / sigma ** 2, 0.0)
            parts.append((r, J, w))
            n_use_tot += int(use.sum())
        scale = min(1.0, n_eff / max(n_use_tot, 1))
        for r, J, w in parts:
            Hd += scale * (J * w[:, None]).T @ J
            gd += scale * (J * (w * r)[:, None]).sum(0)
        dprior = x - prior
        dprior[2] = wrap(dprior[2])
        H = Hd + Pinv
        g = gd + Pinv @ dprior
        try:
            step = -np.linalg.solve(H, g)
        except np.linalg.LinAlgError:
            break
        x = x + step
        x[2] = wrap(x[2])
        if np.all(np.abs(step[:3]) < 1e-5):
            break
    n_in, n_inside, n_far, sq = 0, 0, 0, []
    for i, (lm, pts, sigma) in enumerate(sets):
        if len(pts) == 0:
            continue
        r, J, inside, dist, over, p = resid(i, lm, pts, x)
        inl = inside & (dist < gate) & (np.abs(over) < 0.02) & (np.abs(r) < 0.03)
        n_in += int(inl.sum())
        n_inside += int(inside.sum())
        c, s = math.cos(x[2]), math.sin(x[2])
        wx = x[0] + c * p[:, 0] - s * p[:, 1]
        wy = x[1] + s * p[:, 0] + c * p[:, 1]
        n_far += int(((wx < -0.10) | (wx > field[0] + 0.10) | (wy < -0.10) | (wy > field[1] + 0.10)).sum())
        sq.append(r[inl] ** 2)
    sq = np.concatenate(sq) if sq else np.zeros(0)
    rms = float(np.sqrt(sq.mean())) if len(sq) else 1.0
    frac = n_in / max(n_inside, 1)
    C = np.linalg.inv(H)
    return MatchResult(x[:3].copy(), C[:3, :3], n_in, frac, rms, n_in >= 25 and frac >= 0.35,
                       n_in / max(n_inside + n_far, 1),
                       x[3:].copy() if k else None, C[3:, 3:] if k else None)


class Coverage:
    """Negative evidence for the global start: of the map tape that SHOULD be visible from a
    hypothesised pose, what fraction was actually detected? A shifted pose can make every
    detected point fit some line (high inlier count) but then predicts tape that isn't seen."""

    def __init__(self, segments, visible_xy, cell=0.03, step=0.01):
        s = []
        for kind, c, a, b in segments:
            t = np.arange(a, b, step)
            s.append(np.stack([np.full_like(t, c), t], 1) if kind == "v" else np.stack([t, np.full_like(t, c)], 1))
        self.samples = np.vstack(s)
        self.cell = cell
        self.vis = self._cells(visible_xy)

    def _cells(self, xy):
        k = np.floor(np.asarray(xy) / self.cell).astype(np.int64)
        return set(map(tuple, k))

    def __call__(self, pose, det_xy):
        det = self._cells(det_xy)
        det = {(i + di, j + dj) for (i, j) in det for di in (-1, 0, 1) for dj in (-1, 0, 1)}
        c, s = math.cos(pose[2]), math.sin(pose[2])
        d = self.samples - pose[:2]
        rx, ry = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        k = np.floor(np.stack([rx, ry], 1) / self.cell).astype(np.int64)
        pred = [tuple(q) for q in k if tuple(q) in self.vis]
        if not pred:
            return 0.0, 0
        hit = sum(q in det for q in pred)
        return hit / len(pred), len(pred)


GRID = ((-0.08, 0.0, 0.08), (-0.08, 0.0, 0.08), (-0.05, 0.0, 0.05))


def init_from_hypotheses(sets, hypotheses, yaw0=0.0, coverage=None, grid=GRID):
    """Global start: try each candidate start sector with a small grid of offsets
    (grid = dx values, dy values, dyaw values).
    Score = precision (fraction of detections on the map) x coverage (fraction of the
    expected tape that was detected) when a Coverage model is given."""
    det_xy = np.vstack([p for _, p, _ in sets if len(p)]) if any(len(p) for _, p, _ in sets) else np.zeros((0, 2))
    scored = []
    for k, (hx, hy) in enumerate(hypotheses):
        sector_best = None
        for dx in grid[0]:
            for dy in grid[1]:
                for dth in grid[2]:
                    m = match_lines(sets, np.array([hx + dx, hy + dy, yaw0 + dth]), None, iters=12)
                    score = m.n_in - 400 * m.rms_in
                    if sector_best is None or score > sector_best[0]:
                        sector_best = (score, m)
        score, m = sector_best
        if coverage is not None:
            cov, npred = coverage(m.pose, det_xy)
            m.coverage = cov
            score = 1000.0 * m.frac_all * cov + 1e-3 * m.n_in
        scored.append((score, k, m))
    scored.sort(key=lambda t: -t[0])
    best = scored[0]
    margin = best[0] - scored[1][0] if len(scored) > 1 else float("inf")
    return best[1], best[2], margin, scored


class EKF:
    """State: x, y, yaw, gx, gy. gx/gy are the odometry gains (true body motion =
    gain * encoder motion). Wheel scale and strafe slip are systematic, so they are
    estimated instead of being treated as white noise - white noise integrates as
    sqrt(distance) and makes the filter overconfident after a long strafe.
    `mu`/`P` expose the pose part; `x`/`Pf` the full state."""

    def __init__(self, mu, P, gains=(1.0, 1.0), gain_sd=(0.02, 0.07), gain_walk=(0.003, 0.02),
                 odo_white=(0.01, 0.015), gyro_noise=0.002, history_s=1.0):
        self.x = np.array([*mu, *gains], dtype=float)
        self.Pf = np.zeros((5, 5))
        self.Pf[:3, :3] = P
        self.Pf[3, 3], self.Pf[4, 4] = gain_sd[0] ** 2, gain_sd[1] ** 2
        self.gw = gain_walk                 # gain random walk, per sqrt(second)
        self.kw = odo_white                 # white part, fraction of each step
        self.gn = gyro_noise
        self.hist = deque()                 # (t, x, Pf, input)
        self.t = 0.0
        self.hist_s = history_s

    @property
    def mu(self):
        return self.x[:3].copy()

    @property
    def P(self):
        return self.Pf[:3, :3].copy()

    @property
    def gains(self):
        return self.x[3:].copy()

    def _prop(self, x, Pf, dxb, dyb, dth, dt):
        px, py, th, gx, gy = x
        ux, uy = gx * dxb, gy * dyb
        c, s = math.cos(th), math.sin(th)
        xn = np.array([px + c * ux - s * uy, py + s * ux + c * uy, wrap(th + dth), gx, gy])
        F = np.eye(5)
        F[0, 2], F[1, 2] = -s * ux - c * uy, c * ux - s * uy
        F[0, 3], F[1, 3] = c * dxb, s * dxb
        F[0, 4], F[1, 4] = -s * dyb, c * dyb
        G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        Qb = np.diag([(self.kw[0] * abs(dxb) + 4e-5) ** 2 + (0.01 * abs(dyb)) ** 2,
                      (self.kw[1] * abs(dyb) + 4e-5) ** 2 + (0.01 * abs(dxb)) ** 2,
                      self.gn ** 2 * dt + (0.003 * abs(dth)) ** 2])
        Pn = F @ Pf @ F.T
        Pn[:3, :3] += G @ Qb @ G.T
        Pn[3, 3] += self.gw[0] ** 2 * dt
        Pn[4, 4] += self.gw[1] ** 2 * dt
        return xn, Pn

    def predict(self, t, dxb, dyb, dth, dt):
        self.x, self.Pf = self._prop(self.x, self.Pf, dxb, dyb, dth, dt)
        self.t = t
        self.hist.append((t, self.x.copy(), self.Pf.copy(), (dxb, dyb, dth, dt), []))
        while self.hist and self.hist[0][0] < t - self.hist_s:
            self.hist.popleft()

    def _index_at(self, tc):
        best, bi = None, -1
        for i, item in enumerate(self.hist):
            if best is None or abs(item[0] - tc) < abs(best[0] - tc):
                best, bi = item, i
        return bi

    def state_at(self, tc):
        i = self._index_at(tc)
        if i < 0:
            return self.t, self.mu, self.P
        t, x, Pf, _, _ = self.hist[i]
        return t, x[:3].copy(), Pf[:3, :3].copy()

    def _condition(self, x, Pf, pose, cov):
        """Pose posterior (from a fit that already used this prior) -> full-state update."""
        Ppp = Pf[:3, :3]
        A = Pf[:, :3] @ np.linalg.inv(Ppp)
        d = pose - x[:3]
        d[2] = wrap(d[2])
        xn = x + A @ d
        xn[2] = wrap(xn[2])
        Pn = Pf - A @ (Ppp - cov) @ A.T
        Pn = (Pn + Pn.T) / 2
        w, V = np.linalg.eigh(Pn)
        return xn, (V * np.maximum(w, 1e-12)) @ V.T

    def apply_delayed(self, tc, new_pose_tc, new_P_tc):
        """Correct the state at capture time tc, then re-run the odometry recorded since."""
        i = self._index_at(tc)
        if i < 0:
            self.x, self.Pf = self._condition(self.x, self.Pf, new_pose_tc, new_P_tc)
            return
        h = list(self.hist)
        t_i, x_i, P_i, u_i, m_i = h[i]
        x, Pf = self._condition(x_i, P_i, new_pose_tc, new_P_tc)
        h[i] = (t_i, x.copy(), Pf.copy(), u_i, m_i)
        for k in range(i + 1, len(h)):
            t_k, _, _, u, meas = h[k]
            x, Pf = self._prop(x, Pf, *u)
            # replay the direct updates (ToF) made since tc - otherwise every delayed camera
            # fix silently undoes them
            for z, R, mask in meas:
                x, Pf = self._lin(x, Pf, z, R, mask)
            h[k] = (t_k, x.copy(), Pf.copy(), u, meas)
        self.hist = deque(h)
        self.x, self.Pf = x, Pf

    def inflate_pose(self, Q3):
        """Relocalisation: add pose uncertainty now and in the history (gains kept)."""
        def inf(Pf):
            Pf = Pf.copy()
            Pf[:3, :3] += Q3
            return Pf
        self.Pf = inf(self.Pf)
        self.hist = deque((t, x, inf(Pf), u, m) for (t, x, Pf, u, m) in self.hist)

    @staticmethod
    def _innov(x, z, mask):
        innov = z - x[mask]
        if 2 in mask:
            innov[mask.index(2)] = wrap(innov[mask.index(2)])
        return innov

    def _lin(self, x, Pf, z, R, mask):
        Hm = np.eye(5)[mask]
        S = Hm @ Pf @ Hm.T + R
        K = Pf @ Hm.T @ np.linalg.inv(S)
        x = x + K @ self._innov(x, z, mask)
        x[2] = wrap(x[2])
        return x, (np.eye(5) - K @ Hm) @ Pf

    def update_xy_yaw(self, z, R, mask):
        """Linear update on selected pose components (mask: list of indices into x, y, yaw)."""
        z, R = np.asarray(z, float), np.atleast_2d(np.asarray(R, float))
        Hm = np.eye(5)[mask]
        innov = self._innov(self.x, z, mask)
        S = Hm @ self.Pf @ Hm.T + R
        if innov @ np.linalg.solve(S, innov) > 16.0:
            return False
        self.x, self.Pf = self._lin(self.x, self.Pf, z, R, mask)
        if self.hist:
            t, _, _, u, meas = self.hist[-1]
            meas.append((z, R, list(mask)))
            self.hist[-1] = (t, self.x.copy(), self.Pf.copy(), u, meas)
        return True
