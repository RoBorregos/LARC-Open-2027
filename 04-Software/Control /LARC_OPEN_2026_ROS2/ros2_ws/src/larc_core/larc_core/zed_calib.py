"""ZED position calibration from a spin in place, using the ZED SDK's own positional tracking.

While the robot turns on the spot the ZED (tracking itself visually + IMU, in a gravity-aligned
world frame W whose floor is z = 0 when `pos_tracking.floor_alignment` is on) moves on a circle
around the robot's rotation axis. The circle's radius and phase give the camera centre's x, y in
base_link; the mean tracked z is its height above the floor; the tracked pitch / roll are the mount
pitch / roll (the robot stands on a level floor). A short straight drive forward and back gives the
mount yaw: the direction the camera actually travels, seen from the camera.

The robot never spins exactly about base_link. Whatever part of that the wheel encoders see
(unequal wheel speeds) is integrated and removed; a slow wander is fitted as a constant drift.
A rotation centre that stays offset WITHOUT the encoders seeing it (one wheel slipping) looks
exactly like a camera offset and cannot be separated by any spin: it shows up as the difference
between the CCW and CW spins, which the result reports. Spin slowly on a clean floor.

Pure numpy, no ROS: the mission routine collects samples, this fits them.
"""
from __future__ import annotations

import math

import numpy as np

from .localizer import wrap


def _rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def mount_yaw_from_drive(samples) -> tuple[float | None, int]:
    """Samples of a straight drive (phase 'fwd' / 'back'): the direction the camera travelled in W
    (end to end, so the per-pose tracking jitter averages out) vs the camera's own yaw.
    Returns (mount yaw rad, number of drive phases used)."""
    est = []
    for ph, sign in (("fwd", 0.0), ("back", math.pi)):
        s = [x for x in samples if x["phase"] == ph]
        if len(s) < 5:
            continue
        d = np.asarray(s[-1]["cam"][:2]) - np.asarray(s[0]["cam"][:2])
        if np.linalg.norm(d) < 0.1:
            continue
        heading = math.atan2(d[1], d[0]) - sign               # robot +x direction in W
        psi = np.array([x["cam"][3] for x in s])
        psi_m = math.atan2(np.mean(np.sin(psi)), np.mean(np.cos(psi)))
        est.append(wrap(psi_m - heading))
    if not est:
        return None, 0
    return math.atan2(np.mean(np.sin(est)), np.mean(np.cos(est))), len(est)


def fit_spin(samples, mount_yaw: float, assume_centered: bool = False):
    """Least squares over the spin samples (phases 'ccw' / 'cw'):

        cam_xy(t) = b0[phase] + v[phase] * t + d(t) + R(theta(t)) @ p

    theta = camera yaw - mount yaw (robot yaw in W), d = base_link displacement the encoders saw
    (body-frame odometry steps rotated by theta), p = camera centre in base_link (y fixed to 0 when
    assume_centered). Returns (p, residual rms m, per-phase p or None)."""
    phases = [ph for ph in ("ccw", "cw") if any(s["phase"] == ph for s in samples)]
    if not phases:
        raise ValueError("no spin samples")
    rows, rhs = [], []
    n_p = 1 if assume_centered else 2
    n = n_p + 4 * len(phases)
    for k, ph in enumerate(phases):
        s = [x for x in samples if x["phase"] == ph]
        t0 = s[0]["t"]
        d = np.zeros(2)
        prev = None
        for x in s:
            th = wrap(x["cam"][3] - mount_yaw)
            if prev is not None and x.get("odom") is not None and prev.get("odom") is not None:
                o0, o1 = np.asarray(prev["odom"], float), np.asarray(x["odom"], float)
                body = _rot(-o0[2]) @ (o1[:2] - o0[:2])                 # encoder step, body frame
                d = d + _rot(wrap(prev["cam"][3] - mount_yaw)) @ body
            prev = x
            R = _rot(th)
            for i in range(2):
                r = np.zeros(n)
                r[:n_p] = R[i, :n_p]
                base = n_p + 4 * k
                r[base + i] = 1.0                                     # b0
                r[base + 2 + i] = x["t"] - t0                         # drift
                rows.append(r)
                rhs.append(x["cam"][i] - d[i])
    A, y = np.array(rows), np.array(rhs)
    sol, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ sol
    p = np.array([sol[0], 0.0 if assume_centered else sol[1]])
    per = None
    if len(phases) > 1:
        per = {}
        for ph in phases:
            try:
                per[ph] = fit_spin([x for x in samples if x["phase"] == ph], mount_yaw, assume_centered)[0].tolist()
            except (ValueError, np.linalg.LinAlgError):
                per[ph] = None
    return p, float(np.sqrt(np.mean(res ** 2))), per


def calibrate(samples, mount_yaw_deg: float = 180.0, assume_centered: bool = False) -> dict:
    """samples: [{"t", "phase": ccw|cw|fwd|back, "cam": (x, y, z, yaw, pitch, roll) of the ZED centre in
    W, "odom": (x, y, yaw) wheel/gyro dead reckoning or None}]. mount_yaw_deg: the nominal mount yaw,
    used when there is no drive phase. Returns the result dict the WebUI shows (metres, degrees)."""
    spin = [s for s in samples if s["phase"] in ("ccw", "cw")]
    if len(spin) < 20:
        raise ValueError(f"only {len(spin)} ZED poses during the spin (is the ZED pose topic up?)")
    turned = 0.0
    for a, b in zip(spin[:-1], spin[1:]):
        if a["phase"] == b["phase"]:
            turned += abs(wrap(b["cam"][3] - a["cam"][3]))
    yaw_m, n_drive = mount_yaw_from_drive(samples)
    nominal = math.radians(mount_yaw_deg)
    if yaw_m is None:
        yaw_m = nominal
    p, rms, per = fit_spin(spin, yaw_m, assume_centered)
    cam = np.array([s["cam"] for s in samples])
    z = float(np.median(cam[:, 2]))
    pitch = float(np.degrees(np.median(cam[:, 4])))
    roll = float(np.degrees(np.median(cam[:, 5])))
    out = {"x": round(float(p[0]), 4), "y": round(float(p[1]), 4), "z": round(z, 4),
           "pitch_deg": round(pitch, 2), "roll_deg": round(roll, 2),
           "yaw_deg": round(math.degrees(yaw_m) % 360.0, 2), "yaw_measured": n_drive > 0,
           "residual_mm": round(1000 * rms, 1), "turned_deg": round(math.degrees(turned), 0),
           "samples": len(samples), "assume_centered": assume_centered}
    if per and all(v is not None for v in per.values()):
        a, b = np.array(per["ccw"]), np.array(per["cw"])
        out["ccw_xy"] = [round(float(v), 4) for v in a]
        out["cw_xy"] = [round(float(v), 4) for v in b]
        out["spread_mm"] = round(1000 * float(np.linalg.norm(a - b)), 1)
    warn = []
    if abs(z) < 0.05:
        warn.append("height ~0: the ZED world is not floor-aligned (zed_wrapper pos_tracking.floor_alignment: true)")
    if out.get("spread_mm", 0.0) > 15.0:
        warn.append("CCW and CW spins disagree: the robot is not turning about its centre (slip); "
                    "spin slower / clean the wheels and repeat")
    if rms > 0.01:
        warn.append("large residual: ZED tracking jumped or the robot slid")
    if math.degrees(turned) < 300:
        warn.append("less than one turn of data")
    out["warnings"] = warn
    out["ok"] = not warn
    return out
