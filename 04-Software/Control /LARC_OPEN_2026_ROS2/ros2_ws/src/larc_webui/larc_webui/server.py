"""LARC WebUI: FastAPI + WebSocket dashboard.

  ros2 run larc_webui webui --ros-args -p port:=8080 -p mode:=sim      # inside the ROS graph
  python -m larc_webui.server --mock --seed 3                          # no ROS: MuJoCo pipeline + emulator

HTTP API (JSON):
  GET  /api/health                      liveness (+ backend ready, link)
  GET  /api/state                       full dashboard state
  GET  /api/field                       static field geometry (48 slots, pools, boxes, sectors)
  POST /api/mission   {command, round_json?}   start | stop | reset | estop | release
  POST /api/round     {round} | {seed}  bean map / pools / boxes for the next start (sim: new seed)
  POST /api/estop     {on}
  POST /api/test      {test, args}      larc_core.protocol.build_command names (motor_pwm, servo_deg, ...)
  POST /api/drive     {vx, vy, wz}      omni jog (component test, raw); re-send every 100 ms, deadman 0.3 s
  POST /api/control   {mode}            manual | auto: manual teleop pre-empts (pauses) the mission
  POST /api/teleop    {fx, fy, spin, speed?, spin_speed?}   manual drive, key axes in [-1, 1]
                                        (W/S fx, A/D fy, Q/E spin); fx/fy hold the heading, spin releases it.
                                        Re-send every 100 ms while a key is held; deadman 0.3 s
  POST /api/zero      {what}            enc | bno | tilt | localization
  POST /api/routine   {name, params}    robot tests (larc_core.mission.ROUTINES): square {side, speed, laps,
                                        direction} (chassis only, heading locked) | game_path (the mission route
                                        on ZED localization, no actuators) | zed_cal {spin_rate, turns, drive_m,
                                        assume_centered} (ZED position from a spin); stop with /api/mission stop.
                                        Progress + result: state.mission.routine
  POST /api/localization/estimate {x, y, yaw_deg, sd?: [sx, sy, syaw_deg]} | {clear: true}
                                        operator pose estimate ("Set pose" on the field map)
  POST /api/zed_calibration/apply {x, y, z, pitch_deg?, yaw_deg?}
                                        ZED centre -> robot.yaml cam_* of localization / vision / mission
                                        (Save, then restart the nodes)
  GET  /api/config                      robot.yaml params + calibration.yaml + sorting.yaml
  POST /api/config    {kind, node?, name?, path?, key?, sub?, value, apply?}
                                        kind calibration + apply: also send it to the Teensy now (servo pose,
                                        servo limits, wheel gains, yaw_pid); Push / save_config persists it
  POST /api/config/push                 calibration -> Teensy (servo_limits, servo_pose_set, wheel_gains,
                                        yaw_gains, save_config)
  POST /api/config/save                 write the YAML files
  GET  /api/config/export?fmt=yaml|json
  GET  /api/firmware?since=N            Teensy flashing: availability, uploaded .hex, progress, log lines >= N
  POST /api/firmware/hex?name=F         raw Intel HEX body (validated for Teensy 4.1 flash), max 16 MB
  POST /api/firmware/flash {source}     hex | build: e-stops the robot, then runs scripts/flash_teensy.sh
  WS   /ws                              state JSON at 10 Hz
  WS   /ws/video                        binary JPEG frames (ZED + AI overlay)
  GET  /video.mjpg                      the same as an MJPEG stream
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
from pathlib import Path
import sys
import time

from fastapi import Body, FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

from larc_core import protocol as P
from larc_core.mission import ROUTINES
from larc_core.teleop import axes_to_twist

from . import field
from .backend_base import Backend, JogWatchdog
from .config_store import ConfigStore
from .flash import MAX_HEX_BYTES, FlashJob, HexError

STATIC = Path(__file__).resolve().parent / "static"
MAX_TRAIL = 400
WHEELS = ("UL", "UR", "LL", "LR")
TELEOP_SPEED = (0.05, 0.5, 0.25)        # m/s: min, max, default
TELEOP_SPIN = (0.2, 2.0, 1.0)           # rad/s
ZED_NODES = {"localization": ("cam_x", "cam_y", "cam_z", "cam_pitch_deg", "cam_yaw_deg"),
             "vision": ("cam_x", "cam_y", "cam_z", "cam_pitch_deg", "cam_yaw_deg"),
             "mission": ("cam_pitch_deg", "cam_yaw_deg"),
             "mujoco_sim": ("cam_x", "cam_y", "cam_height", "cam_pitch_deg", "cam_yaw_deg")}
ZED_LIMITS = {"x": (-0.5, 0.5), "y": (-0.4, 0.4), "z": (0.05, 0.8), "pitch_deg": (-90.0, 90.0),
              "yaw_deg": (-360.0, 360.0)}


def _decimate(pts, n=MAX_TRAIL):
    if len(pts) <= n:
        return pts
    step = len(pts) / n
    out = [pts[int(i * step)] for i in range(n)]
    out[-1] = pts[-1]
    return out


def calibration_commands(cal: dict, path: list | None = None) -> list[tuple[str, list, str]]:
    """calibration.yaml -> Teensy TEST commands [(name, args, label)]: everything, or only what `path` touches.
    Fields without a protocol command (ff_offset, ppr, omega_min, ...) are firmware compile-time values."""
    out = []
    servos, wheels, yp = cal.get("servos", {}), cal.get("wheels", {}), cal.get("yaw_pid")
    head = path[0] if path else None
    for name, s in servos.items():
        if head not in (None, "servos") or (path and len(path) > 1 and path[1] != name):
            continue
        sub = path[2] if path and len(path) > 2 else None
        if sub in (None, "channel", "min_us", "max_us", "min_deg", "max_deg"):
            out.append(("servo_limits", [s["channel"], s["min_us"], s["max_us"], s["min_deg"], s["max_deg"]],
                        f"{name} limits"))
        if sub in (None, "poses") and name in P.SERVO_POSES:
            for k, pose in enumerate(P.SERVO_POSES[name]):
                if pose in s.get("poses", {}) and (sub is None or len(path) < 4 or path[3] == pose):
                    out.append(("servo_pose_set", [P.SERVO_IDS[name], k, s["poses"][pose]], f"{name} {pose}"))
    for i, w in enumerate(WHEELS):
        g = wheels.get(w)
        if not g or head not in (None, "wheels") or (path and len(path) > 1 and path[1] != w):
            continue
        if path and len(path) > 2 and path[2] not in ("kp", "ki", "kd", "ff_slope"):
            continue
        out.append(("wheel_gains", [i, g["kp"], g["ki"], g["kd"], g["ff_slope"]], f"wheel {w}"))
    if yp and head in (None, "yaw_pid") and not (path and len(path) > 1 and path[1] not in ("kp", "ki", "kd", "omega_max")):
        out.append(("yaw_gains", [yp["kp"], yp["ki"], yp["kd"], yp["omega_max"]], "yaw_pid"))
    return out


def create_app(backend: Backend, store: ConfigStore, state_hz: float = 10.0) -> FastAPI:
    app = FastAPI(title="LARC OPEN 2026 WebUI", version="1.0")
    jog = JogWatchdog(backend)
    geom = field.geometry()
    flash = FlashJob(getattr(backend, "mode", "base"))
    app.state.backend, app.state.store, app.state.jog, app.state.flash = backend, store, jog, flash

    @app.on_event("shutdown")
    def _shutdown():
        jog.stop()

    def state():
        s = backend.state()
        s["trail"] = _decimate(s["trail"])
        s["truth_trail"] = _decimate(s["truth_trail"])
        return s

    # ------------------------------------------------------------------ pages
    @app.get("/", include_in_schema=False)
    def index():
        return FileResponse(STATIC / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    # ------------------------------------------------------------------ read
    @app.get("/api/health")
    def health():
        s = backend.state(trails=False)
        ready = getattr(backend, "ready", None)
        return {"ok": True, "mode": s["mode"], "t": s["t"], "link_up": s["link"]["up"],
                "estop": s["link"]["estop"], "backend_ready": True if ready is None else ready.is_set(),
                "backend_error": getattr(backend, "error", None), "mission": s["mission"]["state"],
                "localization": s["loc"]["state"]}

    @app.get("/api/state")
    def get_state():
        return state()

    @app.get("/api/field")
    def get_field():
        return geom

    # ------------------------------------------------------------------ mission
    @app.post("/api/mission")
    def mission(body: dict = Body(...)):
        cmd = str(body.get("command", ""))
        if cmd not in ("start", "stop", "reset", "estop", "release", "manual", "auto"):
            raise HTTPException(400, f"unknown command {cmd!r}")
        rj = body.get("round_json") or ""
        if isinstance(rj, dict):
            rj = json.dumps(rj)
        ok, msg = backend.mission(cmd, rj)
        return {"ok": ok, "message": msg}

    @app.post("/api/round")
    def set_round(body: dict = Body(...)):
        rnd = body.get("round", body)
        if "seed" not in rnd:
            try:
                from larc_core.mission import RoundInfo
                RoundInfo.from_dict(rnd)
            except Exception as e:  # noqa: BLE001
                raise HTTPException(400, f"invalid round: {e}") from e
        ok, msg = backend.set_round(rnd)
        return {"ok": ok, "message": msg}

    @app.post("/api/estop")
    def estop(body: dict = Body(...)):
        on = bool(body.get("on", True))
        if on:
            jog.jog(0, 0, 0)
            backend.teleop(0.0, 0.0, 0.0)
        ok, msg = backend.estop(on)
        return {"ok": ok, "message": msg}

    # ------------------------------------------------------------------ component tests
    @app.post("/api/test")
    def test(body: dict = Body(...)):
        name = str(body.get("test", ""))
        args = body.get("args", []) or []
        try:
            args = [float(a) for a in args]
            P.build_command(name, args)              # validate before sending (400 on bad input)
        except (ValueError, TypeError) as e:
            raise HTTPException(400, str(e)) from e
        return backend.test(name, args)

    @app.post("/api/drive")
    def drive(body: dict = Body(...)):
        s = backend.state(trails=False)
        if s["link"]["estop"] and any(float(body.get(k, 0)) for k in ("vx", "vy", "wz")):
            return {"ok": False, "message": "e-stop engaged"}
        if backend.control_mode() == "manual" and any(float(body.get(k, 0)) for k in ("vx", "vy", "wz")):
            return {"ok": False, "message": "manual mode: drive with W/A/S/D + Q/E (heading lock)"}
        vx, vy, wz = jog.jog(body.get("vx", 0.0), body.get("vy", 0.0), body.get("wz", 0.0))
        return {"ok": True, "cmd": {"vx": vx, "vy": vy, "wz": wz}, "deadman_s": jog.timeout}

    # ------------------------------------------------------------------ manual teleop
    @app.post("/api/control")
    def control(body: dict = Body(...)):
        mode = str(body.get("mode", ""))
        if mode not in ("manual", "auto"):
            raise HTTPException(400, f"mode must be manual or auto, got {mode!r}")
        jog.jog(0, 0, 0)                          # the raw component jog never outlives a mode change
        backend.teleop(0.0, 0.0, 0.0)
        ok, msg = backend.set_control(mode)
        return {"ok": ok, "message": msg, "mode": backend.control_mode()}

    @app.post("/api/teleop")
    def teleop(body: dict = Body(...)):
        try:
            fx, fy, spin = (float(body.get(k, 0.0)) for k in ("fx", "fy", "spin"))
            speed = float(body.get("speed", TELEOP_SPEED[2]))
            spin_speed = float(body.get("spin_speed", TELEOP_SPIN[2]))
        except (TypeError, ValueError) as e:
            raise HTTPException(400, str(e)) from e
        if not all(map(math.isfinite, (fx, fy, spin, speed, spin_speed))):
            raise HTTPException(400, "non-finite value")
        moving = any((fx, fy, spin))
        if backend.control_mode() != "manual":
            if moving:
                return JSONResponse({"ok": False, "message": "switch to MANUAL first (button or M key)"}, 409)
            return {"ok": True, "cmd": [0.0, 0.0, 0.0]}
        if moving and backend.state(trails=False)["link"]["estop"]:
            backend.teleop(0.0, 0.0, 0.0)
            return {"ok": False, "message": "e-stop engaged"}
        speed = min(max(speed, TELEOP_SPEED[0]), TELEOP_SPEED[1])
        spin_speed = min(max(spin_speed, TELEOP_SPIN[0]), TELEOP_SPIN[1])
        vx, vy, wz = axes_to_twist(fx, fy, spin, speed, spin_speed)
        backend.teleop(vx, vy, wz)
        return {"ok": True, "cmd": [round(vx, 3), round(vy, 3), round(wz, 3)], "deadman_s": 0.3}

    @app.post("/api/zero")
    def zero(body: dict = Body(...)):
        what = str(body.get("what", ""))
        r = backend.zero(what)
        if what == "tilt" and r.get("ok"):
            store.set_calibration(["imu", "zed_tilt_zero", "pitch_deg"], round(r["pitch_deg"], 3))
            store.set_calibration(["imu", "zed_tilt_zero", "roll_deg"], round(r["roll_deg"], 3))
            r["stored"] = "calibration.imu.zed_tilt_zero (Save to keep)"
        return r

    # ------------------------------------------------------------------ robot tests / localization
    @app.post("/api/routine")
    def routine(body: dict = Body(...)):
        name = str(body.get("name", ""))
        if name not in ROUTINES:
            raise HTTPException(400, f"unknown test {name!r} (one of {', '.join(ROUTINES)})")
        params = body.get("params") or {}
        if not isinstance(params, dict):
            raise HTTPException(400, "params must be an object")
        if backend.state(trails=False)["link"]["estop"]:
            return {"ok": False, "message": "release the e-stop first"}
        jog.jog(0, 0, 0)
        backend.teleop(0.0, 0.0, 0.0)
        ok, msg = backend.routine(name, params)
        return {"ok": ok, "message": msg}

    @app.post("/api/localization/estimate")
    def estimate(body: dict = Body(...)):
        if body.get("clear"):
            ok, msg = backend.clear_estimate()
            return {"ok": ok, "message": msg}
        try:
            x, y, yaw_deg = (float(body[k]) for k in ("x", "y", "yaw_deg"))
            sd = body.get("sd")
            sd = None if sd is None else (float(sd[0]), float(sd[1]), math.radians(float(sd[2])))
        except (KeyError, TypeError, ValueError, IndexError) as e:
            raise HTTPException(400, f"need x, y, yaw_deg (sd: [sx, sy, syaw_deg]): {e}") from e
        fx, fy = geom["size"]
        if not all(map(math.isfinite, (x, y, yaw_deg))) or not (0.0 <= x <= fx and 0.0 <= y <= fy):
            raise HTTPException(400, "pose outside the field")
        if sd is not None and not all(v > 0 for v in sd):
            raise HTTPException(400, "sd must be positive")
        ok, msg = backend.set_estimate(x, y, math.radians(yaw_deg), sd)
        return {"ok": ok, "message": msg}

    @app.post("/api/zed_calibration/apply")
    def zed_apply(body: dict = Body(...)):
        vals = {}
        for k, (lo, hi) in ZED_LIMITS.items():
            if body.get(k) is None:
                continue
            try:
                v = float(body[k])
            except (TypeError, ValueError) as e:
                raise HTTPException(400, f"{k}: {e}") from e
            if not (math.isfinite(v) and lo <= v <= hi):
                raise HTTPException(400, f"{k} = {v} outside [{lo}, {hi}]")
            vals[k] = round(v, 4)
        if not {"x", "y", "z"} <= vals.keys():
            raise HTTPException(400, "need x, y, z (the ZED centre in base_link, m)")
        key = {"cam_x": "x", "cam_y": "y", "cam_z": "z", "cam_height": "z", "cam_pitch_deg": "pitch_deg",
               "cam_yaw_deg": "yaw_deg"}
        written = []
        for node, names in ZED_NODES.items():
            for name in names:
                if key[name] in vals and store.param(node, name) is not None:   # skip what this yaml lacks
                    store.set_param(node, name, vals[key[name]])
                    written.append(f"{node}.{name}")
        return {"ok": bool(written), "written": written, "values": vals,
                "message": "stored; Save, then restart the nodes (the camera model is built at start-up)"}

    # ------------------------------------------------------------------ config
    @app.get("/api/config")
    def get_config():
        return store.snapshot()

    @app.post("/api/config")
    def set_config(body: dict = Body(...)):
        kind = body.get("kind", "param")
        try:
            if kind == "param":
                node, name = str(body["node"]), str(body["name"])
                value, live = store.set_param(node, name, body["value"])
                applied, msg = backend.set_param(node, name, value) if live else (False, "stored; applies on restart")
                return {"ok": True, "value": value, "live": live, "applied": applied, "message": msg}
            if kind == "calibration":
                path = list(body["path"])
                value = store.set_calibration(path, body["value"])
                if not body.get("apply"):
                    return {"ok": True, "value": value, "message": "stored; Push to Teensy to apply"}
                cmds = calibration_commands(store.calibration(), path)
                if not cmds:
                    return {"ok": True, "value": value, "applied": False,
                            "message": "stored; compiled into the firmware (no live command)"}
                res = [{"label": lab, **backend.test(n, a)} for n, a, lab in cmds]
                ok = all(r.get("ok") for r in res)
                msg = ("applied on the Teensy (Push to Teensy saves it to EEPROM)" if ok else
                       "stored; Teensy: " + "; ".join(f"{r['label']} {r.get('message', 'failed')}"
                                                      for r in res if not r.get("ok")))
                return {"ok": True, "value": value, "applied": ok, "results": res, "message": msg}
            if kind == "sorting":
                s = store.set_sorting(str(body["key"]), str(body.get("sub", "")), body["value"])
                return {"ok": True, "sorting": s, "message": "stored; restart mission node to apply"}
        except KeyError as e:
            raise HTTPException(404, str(e)) from e
        except ValueError as e:
            raise HTTPException(400, str(e)) from e
        raise HTTPException(400, f"unknown kind {kind!r}")

    @app.post("/api/config/push")
    def push_config():
        results = []
        for name, args, label in calibration_commands(store.calibration()):
            try:
                r = backend.test(name, args)
            except ValueError as e:                      # out-of-range value in the YAML
                r = {"ok": False, "message": str(e)}
            results.append({"item": label, **r})
        ok = all(r.get("ok") for r in results)
        if ok:
            results.append({"save_config": True, **backend.test("save_config", [])})
        return {"ok": ok and results[-1].get("ok", False), "results": results}

    @app.post("/api/config/save")
    def save_config():
        return {"ok": True, "written": store.save()}

    @app.get("/api/config/export")
    def export(fmt: str = Query("yaml")):
        try:
            text = store.export(fmt)
        except ValueError as e:
            raise HTTPException(400, str(e)) from e
        media = "application/json" if fmt == "json" else "application/x-yaml"
        return PlainTextResponse(text, media_type=media,
                                 headers={"Content-Disposition": f'attachment; filename="larc_config.{fmt}"'})

    # ------------------------------------------------------------------ Teensy firmware
    @app.get("/api/firmware")
    def firmware(since: int = Query(0, ge=0)):
        return flash.snapshot(since)

    @app.post("/api/firmware/hex")
    async def firmware_hex(request: Request, name: str = Query("firmware.hex")):
        if flash.running:
            return JSONResponse({"ok": False, "message": "a flash is running"}, 409)
        data = bytearray()
        async for chunk in request.stream():
            data += chunk
            if len(data) > MAX_HEX_BYTES:
                raise HTTPException(413, "file too large")
        try:
            info = flash.save_hex(name, bytes(data))
        except HexError as e:
            raise HTTPException(400, f"invalid .hex: {e}") from e
        info.pop("path", None)
        return {"ok": True, "hex": info}

    @app.post("/api/firmware/flash")
    def firmware_flash(body: dict = Body(...)):
        source = str(body.get("source", ""))
        if source not in ("hex", "build"):
            raise HTTPException(400, f"source must be hex or build, got {source!r}")
        ok, why = flash.available()
        if not ok or flash.running:
            return JSONResponse({"ok": False, "message": why if not ok else "a flash is already running"}, 409)
        # safe state before the script runs (it repeats this over ROS): nothing may drive while the Teensy reboots
        safety = []
        for label, fn in (("jog", lambda: (jog.jog(0, 0, 0), (True, ""))[1]),
                          ("teleop", lambda: backend.teleop(0.0, 0.0, 0.0)),
                          ("auto", lambda: backend.set_control("auto")),
                          ("stop", lambda: backend.mission("stop", "")),
                          ("estop", lambda: backend.estop(True))):
            try:
                r = fn()
                safety.append({"step": label, "ok": bool(r[0]) if isinstance(r, tuple) else True})
            except Exception as e:  # noqa: BLE001  (the script retries; a dead link must not block a flash)
                safety.append({"step": label, "ok": False, "message": str(e)})
        ok, msg = flash.start(source)
        if not ok:
            return JSONResponse({"ok": False, "message": msg, "safety": safety}, 409)
        return {"ok": True, "message": msg, "safety": safety}

    # ------------------------------------------------------------------ streams
    @app.websocket("/ws")
    async def ws_state(ws: WebSocket):
        await ws.accept()
        try:
            while True:
                await ws.send_text(json.dumps(state(), default=str))
                await asyncio.sleep(1.0 / state_hz)
        except (WebSocketDisconnect, RuntimeError):
            return

    @app.websocket("/ws/video")
    async def ws_video(ws: WebSocket):
        await ws.accept()
        last = -1
        try:
            while True:
                fid, data = await asyncio.to_thread(backend.wait_jpeg, last, 1.0)
                if data is not None and fid != last:
                    last = fid
                    await ws.send_bytes(data)
        except (WebSocketDisconnect, RuntimeError):
            return

    @app.get("/video.mjpg")
    def mjpeg():
        def gen():
            last = -1
            t_end = time.monotonic() + 3600
            while time.monotonic() < t_end:
                fid, data = backend.wait_jpeg(last, 1.0)
                if data is None or fid == last:
                    continue
                last = fid
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n"
        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")

    @app.exception_handler(TimeoutError)
    async def _timeout(_req, exc):
        return JSONResponse({"ok": False, "message": str(exc)}, status_code=504)

    @app.exception_handler(RuntimeError)
    async def _runtime(_req, exc):
        return JSONResponse({"ok": False, "message": str(exc)}, status_code=503)

    return app


# ---------------------------------------------------------------------- entry points
def _serve(app, host, port):
    import uvicorn
    uvicorn.run(app, host=host, port=port, log_level="warning", ws_ping_interval=20)


def run_mock(argv=None):
    p = argparse.ArgumentParser(description="LARC WebUI without ROS (MuJoCo pipeline + firmware emulator)")
    p.add_argument("--mock", action="store_true")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--seed", type=int, default=3)
    p.add_argument("--robot", default="full")
    p.add_argument("--detector", default="ai")
    p.add_argument("--backend", default="auto")
    p.add_argument("--rtf", type=float, default=1.0, help="real-time factor, 0 = as fast as possible")
    p.add_argument("--config", help="robot.yaml")
    p.add_argument("--calibration", help="calibration.yaml")
    p.add_argument("--sorting", help="sorting.yaml")
    a = p.parse_args(argv)
    from larc_core.sorting import SortingTable
    from .mock_backend import MockBackend
    store = ConfigStore(a.config, a.calibration, a.sorting)
    sorting = SortingTable.load(store.paths["sorting"]) if store.paths["sorting"].exists() else None
    be = MockBackend(seed=a.seed, robot=a.robot, detector=a.detector, backend=a.backend, rtf=a.rtf,
                     sorting=sorting).start()
    try:
        _serve(create_app(be, store), a.host, a.port)
    finally:
        be.shutdown()


def run_ros(args=None):
    import rclpy
    from rclpy.node import Node
    from .ros_backend import RosBackend
    rclpy.init(args=args)
    node = Node("webui")
    g = {k: node.declare_parameter(k, v).value for k, v in (
        ("host", "0.0.0.0"), ("port", 8080), ("mode", "robot"), ("config_file", ""), ("calibration_file", ""),
        ("sorting_file", ""), ("state_hz", 10.0))}
    cal = g["calibration_file"] or (str(Path(g["config_file"]).with_name("calibration.yaml")) if g["config_file"] else None)
    store = ConfigStore(g["config_file"] or None, cal, g["sorting_file"] or None)
    # the ZED mount (IMU tilt / yaw rate on the dashboard) as localization uses it
    be = RosBackend(node, mode=g["mode"], cam_pitch_deg=float(store.param("localization", "cam_pitch_deg", 0.0)),
                    cam_yaw_deg=float(store.param("localization", "cam_yaw_deg", 180.0))).start()
    node.get_logger().info(f"WebUI on http://{g['host']}:{g['port']}  (mode {g['mode']})")
    try:
        _serve(create_app(be, store, g["state_hz"]), g["host"], int(g["port"]))
    finally:
        be.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--mock" in argv:
        return run_mock(argv)
    return run_ros(sys.argv)


if __name__ == "__main__":
    main()
