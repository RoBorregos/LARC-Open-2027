"""Conversions between larc_core types and ROS messages (shared by all nodes, the sim and the WebUI)."""
from __future__ import annotations

import json
import math

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion

from larc_core.localization import Detection, R_to_euler_zyx, R_to_quat, euler_zyx_to_R, quat_to_R

TOF_NAMES = ("front_left", "front_right", "rear_left", "rear_right")


def stamp_to_sec(st: Time) -> float:
    return st.sec + st.nanosec * 1e-9


def sec_to_stamp(t: float) -> Time:
    st = Time()
    st.sec = int(math.floor(t))
    st.nanosec = int(round((t - st.sec) * 1e9)) % 1_000_000_000
    return st


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return q


def quat_to_yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _flat(a):
    return [float(v) for v in np.asarray(a, float).ravel()]


def detection_to_msg(msg, d: Detection, info: dict, pitch: float, roll: float):
    msg.backend = str(info.get("backend", ""))
    msg.infer_ms = float(info.get("infer_ms", 0.0))
    msg.total_ms = float(info.get("total_ms", 0.0))
    msg.pitch, msg.roll = float(pitch), float(roll)
    msg.tape_xy, msg.tape_sig = _flat(d.pts), _flat(d.sigma)
    msg.edge_xy, msg.edge_sig = _flat(d.epts), _flat(d.esigma)
    msg.base_xy, msg.base_sig = _flat(d.bpts), _flat(d.bsig)
    msg.corner_xy, msg.corner_sig = _flat(d.cpts), _flat(d.csig)
    return msg


def msg_to_detection(msg) -> Detection:
    def xy(a):
        return np.asarray(a, float).reshape(-1, 2)
    return Detection(xy(msg.tape_xy), np.asarray(msg.tape_sig, float), xy(msg.edge_xy), np.asarray(msg.edge_sig, float),
                     xy(msg.base_xy), np.asarray(msg.base_sig, float), xy(msg.corner_xy),
                     np.asarray(msg.corner_sig, float))


def tof_to_msg(msg, ranges: dict, status=(0, 0, 0, 0)):
    for n in TOF_NAMES:
        v = ranges.get(n)
        setattr(msg, n, float("nan") if v is None else float(v))
    msg.status = [int(s) for s in status]
    return msg


def msg_to_tof(msg) -> dict:
    out = {}
    for n in TOF_NAMES:
        v = float(getattr(msg, n))
        out[n] = None if math.isnan(v) or v <= 0.0 else v
    return out


def candidates_to_msg(msg, cands, cand_cls):
    msg.candidates = []
    for c in cands:
        m = cand_cls()
        m.intake, m.color = str(c.get("intake", "")), str(c.get("color", ""))
        m.dy, m.dx = float(c.get("dy", 0.0)), float(c.get("dx", 0.0))
        s = list(c.get("slot") or [-1, -1, -1])
        m.slot = [int(s[0]), {"low": 0, "middle": 1, "high": 2}.get(s[1], s[1]) if isinstance(s[1], str) else int(s[1]),
                  int(s[2])]
        msg.candidates.append(m)
    return msg


ROWS = ("low", "middle", "high")


def msg_to_candidates(msg) -> list:
    out = []
    for m in msg.candidates:
        slot = list(m.slot)
        out.append({"intake": m.intake, "color": m.color, "dy": float(m.dy), "dx": float(m.dx),
                    "slot": [slot[0], ROWS[slot[1]] if 0 <= slot[1] < 3 else None, slot[2]]})
    return out


def actuators_to_msg(msg, cmd):
    """larc_core.mission.Command -> ActuatorCommand."""
    msg.elevator = cmd.elevator or ""
    msg.intake_upper, msg.intake_lower = bool(cmd.intake_upper), bool(cmd.intake_lower)
    msg.separator = cmd.separator or "neutral"
    msg.door_benefit1 = bool(cmd.doors.get("benefit1", False))
    msg.door_benefit2 = bool(cmd.doors.get("benefit2", False))
    return msg


def pose_msg_to_zed(pose, center_offset=(0.0, 0.0, 0.0)) -> np.ndarray:
    """geometry_msgs/Pose of the ZED (zed_wrapper ~/pose, camera frame x forward / y left / z up) ->
    (x, y, z, yaw, pitch, roll) of the camera CENTRE: center_offset is the centre in the pose's frame
    (zed_wrapper reports zed_camera_link, the bottom mounting point: the centre is ~15 mm above)."""
    q = pose.orientation
    R = quat_to_R((q.x, q.y, q.z, q.w))
    p = np.array([pose.position.x, pose.position.y, pose.position.z]) + R @ np.asarray(center_offset, float)
    yaw, pitch, roll = R_to_euler_zyx(R)
    return np.array([p[0], p[1], p[2], yaw, pitch, roll])


def zed_to_pose_msg(msg, zp):
    """(x, y, z, yaw, pitch, roll) -> geometry_msgs/Pose (the sim publishes the centre: no offset)."""
    msg.position.x, msg.position.y, msg.position.z = (float(v) for v in zp[:3])
    q = R_to_quat(euler_zyx_to_R(float(zp[3]), float(zp[4]), float(zp[5])))
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = (float(v) for v in q)
    return msg


def zed_camera_params(g: dict) -> dict:
    """robot.yaml cam_* (ZED centre) -> CameraModel / LocalizationConfig kwargs (left lens)."""
    from larc_core.vision import zed_left_lens
    x, y, z = zed_left_lens(g["cam_x"], g["cam_y"], g["cam_z"], g.get("cam_yaw_deg", 0.0))
    return {"x": x, "y": y, "z": z, "pitch_deg": g["cam_pitch_deg"], "yaw_deg": g.get("cam_yaw_deg", 0.0)}


def jdump(obj) -> str:
    def default(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        if isinstance(o, (set, tuple)):
            return list(o)
        return str(o)
    return json.dumps(obj, default=default)
