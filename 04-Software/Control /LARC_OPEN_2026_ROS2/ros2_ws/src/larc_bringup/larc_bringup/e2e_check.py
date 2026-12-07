"""End-to-end check of the running sim stack (sim.launch.py): localization, vision, mission, WebUI.

    ros2 launch larc_bringup sim.launch.py seed:=3 detector:=classical &
    ros2 run larc_bringup e2e_check --duration 60 --report /tmp/e2e.json

Passes when, within --duration seconds of sim time after the mission starts:
  * /clock runs and the localization reaches "tracking" (initialized)
  * EKF vs /sim/ground_truth position RMS < --max-rms (default 0.05 m) and max < 4x that
  * /vision/detections arrive at >= --min-det-hz (sim time)
  * the mission leaves INIT and reaches PICK (or later) with no STOPPED/abort
  * the WebUI answers GET /api/health and pushes state on WS /ws (skipped with --no-webui)
Writes a JSON report and exits 0 (pass) / 1 (fail) / 2 (timeout waiting for the stack).
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
import socket
import sys
import threading
import time
import urllib.request

import rclpy
import rclpy.executors
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from larc_interfaces.msg import FieldDetection, LocalizationStatus, MissionState
from larc_interfaces.srv import MissionCommand

PROGRESS = ["IDLE", "INIT", "TO_TREES", "PICK", "RETURN", "DEPOSIT", "DONE"]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Watcher(Node):
    def __init__(self):
        super().__init__("e2e_check")
        self.lock = threading.Lock()
        self.clock = None
        self.truth = []           # (t, x, y, yaw)
        self.errors = []          # (t, dxy, dyaw)
        self.loc = None
        self.mission = None
        self.max_state = "IDLE"
        self.states = []
        self.det_t = []
        self.sim_status = None
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(PoseStamped, "/sim/ground_truth", self.on_truth, 50)
        self.create_subscription(PoseWithCovarianceStamped, "/localization/pose", self.on_pose, 50)
        self.create_subscription(LocalizationStatus, "/localization/status", self.on_loc, 10)
        self.create_subscription(MissionState, "/mission/state", self.on_mission, 10)
        self.create_subscription(FieldDetection, "/vision/detections", self.on_det, 10)
        self.create_subscription(String, "/sim/status", self.on_sim, 10)
        self.cmd = self.create_client(MissionCommand, "/mission/command")

    @staticmethod
    def stamp(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_clock(self, m):
        self.clock = m.clock.sec + m.clock.nanosec * 1e-9

    def on_truth(self, m):
        p = m.pose
        with self.lock:
            self.truth.append((self.stamp(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
            del self.truth[:-400]

    def on_pose(self, m):
        t = self.stamp(m.header)
        p = m.pose.pose
        with self.lock:
            if not self.truth or self.loc is None or not self.loc.initialized:
                return
            tr = min(self.truth, key=lambda r: abs(r[0] - t))     # nearest truth sample in sim time
            if abs(tr[0] - t) > 0.1:
                return
            dyaw = math.atan2(math.sin(yaw_of(p.orientation) - tr[3]), math.cos(yaw_of(p.orientation) - tr[3]))
            self.errors.append((t, math.hypot(p.position.x - tr[1], p.position.y - tr[2]), dyaw))

    def on_loc(self, m):
        self.loc = m

    def on_mission(self, m):
        self.mission = m
        if not self.states or self.states[-1][1] != m.state:
            self.states.append((self.clock, m.state))
        if m.state in PROGRESS and PROGRESS.index(m.state) > PROGRESS.index(self.max_state):
            self.max_state = m.state

    def on_det(self, m):
        with self.lock:
            self.det_t.append(self.stamp(m.header))

    def on_sim(self, m):
        try:
            self.sim_status = json.loads(m.data)
        except ValueError:
            pass

    def start_mission(self, timeout=20.0) -> tuple[bool, str]:
        if not self.cmd.wait_for_service(timeout_sec=timeout):
            return False, "/mission/command not available"
        fut = self.cmd.call_async(MissionCommand.Request(command="start", round_json=""))
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.05)
        if not fut.done():
            return False, "start timed out"
        r = fut.result()
        return r.ok or "already running" in r.message, r.message


# ---------------------------------------------------------------------- WebUI
def check_http(url: str, timeout=5.0) -> dict:
    try:
        with urllib.request.urlopen(url.rstrip("/") + "/api/health", timeout=timeout) as r:
            body = json.loads(r.read().decode())
        return {"ok": bool(body.get("ok")), "health": body}
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "error": f"{type(e).__name__}: {e}"}


def check_ws(url: str, path="/ws", timeout=5.0) -> dict:
    """Minimal RFC 6455 client (no extra dependency): handshake + read the first text frame."""
    host_port = url.split("://", 1)[-1].split("/", 1)[0]
    host, _, port = host_port.partition(":")
    port = int(port or 80)
    key = base64.b64encode(os.urandom(16)).decode()
    try:
        with socket.create_connection((host, port), timeout=timeout) as s:
            s.sendall((f"GET {path} HTTP/1.1\r\nHost: {host_port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                       f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
            buf = b""
            while b"\r\n\r\n" not in buf:
                chunk = s.recv(4096)
                if not chunk:
                    return {"ok": False, "error": "closed during handshake"}
                buf += chunk
            head, buf = buf.split(b"\r\n\r\n", 1)
            if b" 101 " not in head.split(b"\r\n")[0]:
                return {"ok": False, "error": head.split(b"\r\n")[0].decode(errors="replace")}

            def need(n):
                nonlocal buf
                while len(buf) < n:
                    chunk = s.recv(65536)
                    if not chunk:
                        raise ConnectionError("closed")
                    buf += chunk
            need(2)
            b0, b1 = buf[0], buf[1]
            ln, off = b1 & 0x7F, 2
            if ln == 126:
                need(4)
                ln, off = int.from_bytes(buf[2:4], "big"), 4
            elif ln == 127:
                need(10)
                ln, off = int.from_bytes(buf[2:10], "big"), 10
            need(off + ln)
            if b0 & 0x0F != 1:
                return {"ok": False, "error": f"unexpected opcode {b0 & 0x0F}"}
            state = json.loads(buf[off:off + ln].decode())
            return {"ok": "mission" in state and "loc" in state, "bytes": ln, "mode": state.get("mode"),
                    "mission": state.get("mission", {}).get("state")}
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "error": f"{type(e).__name__}: {e}"}


# ---------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duration", type=float, default=60.0, help="sim seconds to watch after the start")
    ap.add_argument("--wait", type=float, default=180.0, help="wall seconds to wait for the stack to come up")
    ap.add_argument("--max-rms", type=float, default=0.05)
    ap.add_argument("--min-det-hz", type=float, default=2.0)
    ap.add_argument("--webui", default="http://127.0.0.1:8080")
    ap.add_argument("--no-webui", action="store_true")
    ap.add_argument("--no-start", action="store_true", help="the mission is autostarted by the launch file")
    ap.add_argument("--report", default="e2e_report.json")
    a, ros_args = ap.parse_known_args(argv)
    rclpy.init(args=ros_args)
    w = Watcher()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(w)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    rep = {"ok": False, "checks": {}, "args": vars(a)}

    def finish(code):
        with open(a.report, "w", encoding="utf-8") as f:
            json.dump(rep, f, indent=2, default=str)
        print(json.dumps({k: v.get("ok") for k, v in rep["checks"].items()} | {"ok": rep["ok"]}))
        print(f"report: {os.path.abspath(a.report)}")
        # stop the executor thread before tearing down the node: exiting with rclpy still spinning in a
        # daemon thread aborts the process ("terminate called without an active exception", exit 250)
        executor.shutdown(timeout_sec=2.0)
        spin.join(timeout=2.0)
        w.destroy_node()
        rclpy.try_shutdown()
        return code

    t0 = time.monotonic()
    while (w.clock is None or w.loc is None or w.mission is None) and time.monotonic() - t0 < a.wait:
        time.sleep(0.2)
    rep["checks"]["stack_up"] = {"ok": w.clock is not None and w.loc is not None and w.mission is not None,
                                 "clock": w.clock, "wall_s": round(time.monotonic() - t0, 1)}
    if not rep["checks"]["stack_up"]["ok"]:
        rep["error"] = "stack did not come up (no /clock, /localization/status or /mission/state)"
        return finish(2)

    if not a.no_start:
        ok, msg = w.start_mission()
        rep["checks"]["start"] = {"ok": ok, "message": msg}
        if not ok:
            return finish(1)
    t_start = w.clock
    wall_end = time.monotonic() + a.wait + a.duration * 20      # osmesa can run at 0.05x real time
    while w.clock - t_start < a.duration and time.monotonic() < wall_end:
        time.sleep(0.25)
    t_end = w.clock

    loc = w.loc
    rep["checks"]["localization"] = {"ok": bool(loc.initialized) and loc.state == "tracking", "state": loc.state,
                                     "fixes": loc.fixes, "rejected": loc.rejected, "tof_fixes": loc.tof_fixes}
    with w.lock:
        errs = [e for e in w.errors if e[0] >= t_start]
        dets = [t for t in w.det_t if t_start <= t <= t_end]
    if errs:
        rms = math.sqrt(sum(e[1] ** 2 for e in errs) / len(errs))
        mx = max(e[1] for e in errs)
        yaw_rms = math.degrees(math.sqrt(sum(e[2] ** 2 for e in errs) / len(errs)))
        rep["checks"]["pose_vs_truth"] = {"ok": rms < a.max_rms and mx < 4 * a.max_rms, "n": len(errs),
                                          "rms_m": round(rms, 4), "max_m": round(mx, 4),
                                          "yaw_rms_deg": round(yaw_rms, 2)}
    else:
        rep["checks"]["pose_vs_truth"] = {"ok": False, "error": "no EKF/truth pairs (localization never initialized?)"}
    span = max(t_end - t_start, 1e-6)
    rep["checks"]["vision"] = {"ok": len(dets) / span >= a.min_det_hz, "detections": len(dets),
                               "rate_hz": round(len(dets) / span, 2)}
    m = w.mission
    reached = PROGRESS.index(w.max_state) >= PROGRESS.index("PICK")
    rep["checks"]["mission"] = {"ok": reached and m.state != "STOPPED" and not m.abort_reason,
                                "state": m.state, "max_state": w.max_state, "abort_reason": m.abort_reason,
                                "score_estimate": m.score_estimate, "elapsed": round(m.elapsed, 1),
                                "transitions": w.states}
    if w.sim_status:
        rep["sim"] = {"score": w.sim_status.get("score"), "violations": w.sim_status.get("violations")}
    if not a.no_webui:
        h, ws = check_http(a.webui), check_ws(a.webui)
        rep["checks"]["webui_http"] = h
        rep["checks"]["webui_ws"] = ws
    rep["sim_seconds"] = round(t_end - t_start, 1)
    rep["ok"] = all(c.get("ok") for c in rep["checks"].values())
    return finish(0 if rep["ok"] else 1)


if __name__ == "__main__":
    sys.exit(main())
