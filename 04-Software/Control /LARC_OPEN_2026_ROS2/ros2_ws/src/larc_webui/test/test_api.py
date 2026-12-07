"""WebUI API against the mock backend (MuJoCo pipeline + Teensy firmware emulator, no ROS)."""
import json
import math
import time

import pytest

fastapi = pytest.importorskip("fastapi")
pytest.importorskip("httpx")
pytest.importorskip("mujoco")
from fastapi.testclient import TestClient  # noqa: E402

from larc_webui.config_store import ConfigStore  # noqa: E402
from larc_webui.mock_backend import MockBackend  # noqa: E402
from larc_webui.server import create_app  # noqa: E402


@pytest.fixture(scope="module")
def client(tmp_path_factory):
    import os
    os.environ["LARC_CONFIG_DIR"] = str(tmp_path_factory.mktemp("cfg"))
    be = MockBackend(seed=3, detector="classical", rtf=0, overlay_hz=4.0).start()
    assert be.ready.wait(120), "mock simulation did not start"
    assert be.error is None, be.error
    store = ConfigStore()
    with TestClient(create_app(be, store)) as c:
        c.backend = be
        yield c
    be.shutdown()


def wait_for(fn, timeout=20.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        v = fn()
        if v:
            return v
        time.sleep(0.1)
    return None


def test_index_and_static(client):
    r = client.get("/")
    assert r.status_code == 200 and "LARC" in r.text
    assert client.get("/static/app.js").status_code == 200
    assert client.get("/static/style.css").status_code == 200


def test_health(client):
    h = client.get("/api/health").json()
    assert h["ok"] and h["backend_ready"] and h["backend_error"] is None
    assert h["mode"] == "mock"


def test_state_schema(client):
    s = wait_for(lambda: (lambda j: j if j["truth"] and j["link"]["up"] else None)(client.get("/api/state").json()))
    assert s is not None, "no ground truth / link published"   # the EKF pose appears after INIT
    for k in ("pose", "truth", "trail", "loc", "mission", "sensors", "wheels", "round", "vision", "link", "health"):
        assert k in s
    assert len(s["wheels"]["rpm"]) == 4 and len(s["wheels"]["ticks"]) == 4
    assert set(s["sensors"]["tof"]) == {"front_left", "front_right", "rear_left", "rear_right"}
    assert s["link"]["up"], "emulator link should be up"
    assert len(s["trail"]) <= 400


def test_field(client):
    g = client.get("/api/field").json()
    assert len(g["slots"]) == 48
    assert len(g["pools"]) == 5 and len(g["boxes"]) == 5
    assert g["size"] == [3.0, 3.6]


def test_component_test_ack(client):
    r = client.post("/api/test", json={"test": "servo_pose", "args": [2, 1]}).json()
    assert r["ok"], r
    r = client.post("/api/test", json={"test": "motor_pwm", "args": [0, 100, 300]}).json()
    assert r["ok"], r


def test_motor_spin_moves_encoder(client):
    t0 = client.get("/api/state").json()["wheels"]["ticks"][3]
    assert client.post("/api/test", json={"test": "motor_pwm", "args": [3, 150, 600]}).json()["ok"]
    moved = wait_for(lambda: abs(client.get("/api/state").json()["wheels"]["ticks"][3] - t0) > 20, 10)
    assert moved, "M4 LR ticks did not change after a PWM spin"


def test_bad_args_400(client):
    assert client.post("/api/test", json={"test": "motor_pwm", "args": [9, 100, 300]}).status_code == 400
    assert client.post("/api/test", json={"test": "nope", "args": []}).status_code == 400
    assert client.post("/api/mission", json={"command": "dance"}).status_code == 400
    assert client.post("/api/config", json={"kind": "param", "node": "vision", "name": "no_such", "value": 1}).status_code == 404


def test_drive_deadman(client):
    r = client.post("/api/drive", json={"vx": 0.2, "vy": 0, "wz": 0}).json()
    assert r["ok"] and r["cmd"]["vx"] == pytest.approx(0.2)
    assert client.backend.jog[0] == pytest.approx(0.2)
    assert wait_for(lambda: client.backend.jog == (0.0, 0.0, 0.0), 3), "deadman did not stop the jog"
    r = client.post("/api/drive", json={"vx": 5, "vy": 0, "wz": 0}).json()
    assert r["cmd"]["vx"] == pytest.approx(0.5)  # clamped
    client.post("/api/drive", json={"vx": 0, "vy": 0, "wz": 0})


def test_estop_blocks_drive_and_start(client):
    assert client.post("/api/estop", json={"on": True}).json()["ok"]
    assert wait_for(lambda: client.get("/api/state").json()["link"]["estop"], 5)
    assert not client.post("/api/drive", json={"vx": 0.2}).json()["ok"]
    assert not client.post("/api/mission", json={"command": "start"}).json()["ok"]
    assert client.post("/api/estop", json={"on": False}).json()["ok"]
    assert wait_for(lambda: not client.get("/api/state").json()["link"]["estop"], 5)


def test_config_set_save_export(client, tmp_path):
    snap = client.get("/api/config").json()
    assert "vision" in snap["params"] and "servos" in snap["calibration"]
    r = client.post("/api/config", json={"kind": "param", "node": "vision", "name": "tape_thr", "value": "0.42"}).json()
    assert r["ok"] and r["value"] == pytest.approx(0.42) and r["live"] and r["applied"]
    r = client.post("/api/config", json={"kind": "calibration", "path": ["servos", "separator", "max_deg"], "value": 147}).json()
    assert r["ok"] and r["value"] == 147
    bad = client.post("/api/config", json={"kind": "sorting", "key": "class_box", "sub": "ripe", "value": "green"})
    assert bad.status_code == 400
    w = client.post("/api/config/save").json()
    assert w["ok"] and w["written"]
    y = client.get("/api/config/export?fmt=yaml")
    assert y.status_code == 200 and "tape_thr" in y.text
    j = json.loads(client.get("/api/config/export?fmt=json").text)
    assert j["calibration"]["servos"]["separator"]["max_deg"] == 147
    assert client.get("/api/config/export?fmt=xml").status_code == 400


def test_config_push(client):
    r = client.post("/api/config/push").json()
    assert r["ok"], r
    items = [x.get("item", "") for x in r["results"]]
    assert sum(1 for x in items if x.endswith(" limits")) == 5
    assert sum(1 for x in items if x.startswith("wheel ")) == 4
    assert sum(1 for x in items if x in ("separator neutral", "separator left", "separator right")) == 3
    assert sum(1 for x in items if x.startswith(("intake_", "benefit")) and not x.endswith(" limits")) == 8
    assert "yaw_pid" in items and r["results"][-1].get("save_config")


def test_calibrate_servo_pose_live(client):
    emu = client.backend.emu
    r = client.post("/api/config", json={"kind": "calibration", "path": ["servos", "separator", "poses", "left"],
                                         "value": 63, "apply": True}).json()
    assert r["ok"] and r["applied"], r
    assert [x["label"] for x in r["results"]] == ["separator left"]
    assert emu.poses[2][1] == pytest.approx(63.0)
    assert client.get("/api/config").json()["calibration"]["servos"]["separator"]["poses"]["left"] == 63
    # limits go out as servo_limits
    r = client.post("/api/config", json={"kind": "calibration", "path": ["servos", "benefit1", "max_deg"],
                                         "value": 140, "apply": True}).json()
    assert r["applied"] and r["results"][0]["label"] == "benefit1 limits", r
    # without apply it is only stored
    before = (emu.poses[2] or [None, None, None])[2]
    r = client.post("/api/config", json={"kind": "calibration", "path": ["servos", "separator", "poses", "right"],
                                         "value": 140}).json()
    assert r["ok"] and "applied" not in r and (emu.poses[2] or [None] * 3)[2] == before


def test_tune_yaw_and_wheel_live(client):
    emu = client.backend.emu
    r = client.post("/api/config", json={"kind": "calibration", "path": ["yaw_pid", "kp"], "value": 1.7,
                                         "apply": True}).json()
    assert r["applied"], r
    assert emu.yaw_gains[0] == pytest.approx(1.7) and emu.yaw_gains[3] == pytest.approx(0.25)
    r = client.post("/api/config", json={"kind": "calibration", "path": ["wheels", "LR", "kp"], "value": 0.9,
                                         "apply": True}).json()
    assert r["applied"] and r["results"][0]["label"] == "wheel LR", r
    # no live command for these: stored, reported as not applied
    r = client.post("/api/config", json={"kind": "calibration", "path": ["yaw_pid", "deadband_deg"], "value": 2.0,
                                         "apply": True}).json()
    assert r["ok"] and r["applied"] is False and "compiled" in r["message"]
    # the firmware rejects omega_max > 1: stored, reported as failed
    r = client.post("/api/config", json={"kind": "calibration", "path": ["yaw_pid", "omega_max"], "value": 1.5,
                                         "apply": True}).json()
    assert r["ok"] and r["applied"] is False, r
    client.post("/api/config", json={"kind": "calibration", "path": ["yaw_pid", "omega_max"], "value": 0.25})


def test_teleop_params_live(client):
    r = client.post("/api/config", json={"kind": "param", "node": "mission", "name": "teleop_kp", "value": 3.1}).json()
    assert r["ok"] and r["live"] and r["applied"], r
    assert client.backend.manual.teleop.cfg.kp == pytest.approx(3.1)
    assert "teleop_kp" in client.get("/api/config").json()["live"]["mission"]


def test_calibration_commands_filter():
    from larc_webui.server import calibration_commands
    cal = {"servos": {"separator": {"channel": 2, "min_us": 500, "max_us": 2500, "min_deg": 58, "max_deg": 147,
                                    "poses": {"neutral": 101, "left": 57, "right": 148}}},
           "wheels": {"UL": {"kp": 1, "ki": 2, "kd": 0, "ff_slope": 0.1, "ff_offset": 3}},
           "yaw_pid": {"kp": 1.2, "ki": 0.002, "kd": 0.04, "omega_max": 0.25, "omega_min": 0.12}}
    assert len(calibration_commands(cal)) == 1 + 3 + 1 + 1
    assert calibration_commands(cal, ["servos", "separator", "poses", "right"]) == [
        ("servo_pose_set", [2, 2, 148], "separator right")]
    assert [c[0] for c in calibration_commands(cal, ["servos", "separator", "min_deg"])] == ["servo_limits"]
    assert calibration_commands(cal, ["wheels", "UL", "ff_offset"]) == []
    assert calibration_commands(cal, ["yaw_pid", "omega_min"]) == []
    assert calibration_commands(cal, ["imu", "zed_tilt_zero", "pitch_deg"]) == []


def test_zero(client):
    assert client.post("/api/zero", json={"what": "enc"}).json()["ok"]
    r = client.post("/api/zero", json={"what": "tilt"}).json()
    assert r["ok"] and abs(r["pitch_deg"]) < 5 and abs(r["roll_deg"]) < 5
    cal = client.get("/api/config").json()["calibration"]
    assert cal["imu"]["zed_tilt_zero"]["pitch_deg"] == pytest.approx(round(r["pitch_deg"], 3))


def test_ws_state(client):
    with client.websocket_connect("/ws") as ws:
        s = json.loads(ws.receive_text())
        assert "mission" in s and "pose" in s


def test_ws_video(client):
    with client.websocket_connect("/ws/video") as ws:
        data = ws.receive_bytes()
        assert data[:2] == b"\xff\xd8", "not a JPEG"


def test_mission_start_progress(client):
    # component tests above moved the robot; a reset puts it back in the start sector (as on the field)
    assert client.post("/api/mission", json={"command": "reset"}).json()["ok"]
    r = client.post("/api/mission", json={"command": "start"}).json()
    assert r["ok"], r
    st = wait_for(lambda: (lambda m: m if m["state"] not in ("IDLE", "INIT") else None)(
        client.get("/api/state").json()["mission"]), 60)
    wait_for(lambda: client.get("/api/state").json()["loc"]["state"] == "tracking", 30)
    assert st is not None, "mission did not leave INIT"
    s = client.get("/api/state").json()
    assert s["pose"] and s["loc"]["initialized"]
    err = ((s["pose"]["x"] - s["truth"]["x"]) ** 2 + (s["pose"]["y"] - s["truth"]["y"]) ** 2) ** 0.5
    assert err < 0.10, f"EKF vs truth {err:.3f} m"
    assert client.post("/api/mission", json={"command": "start"}).json()["ok"] is False  # already running
    # jog is refused while the mission drives
    assert client.post("/api/mission", json={"command": "stop"}).json()["ok"]
    assert client.post("/api/round", json={"seed": 5}).json()["ok"]


def _hold_keys(client, secs, **axes):
    """Re-send like the browser does while keys are held (every 50 ms), then release."""
    t0, r = time.monotonic(), None
    while time.monotonic() - t0 < secs:
        r = client.post("/api/teleop", json=axes).json()
        time.sleep(0.05)
    client.post("/api/teleop", json={"fx": 0, "fy": 0, "spin": 0})
    return r


def _truth(client):
    return client.get("/api/state").json()["truth"]


def _stopped(client):
    s = client.get("/api/state").json()
    return s if s["control"]["lock"] == "idle" and s["control"]["cmd"] == [0.0, 0.0, 0.0] else None


def test_manual_teleop_heading_lock(client):
    assert client.post("/api/mission", json={"command": "reset"}).json()["ok"]
    assert client.post("/api/control", json={"mode": "bogus"}).status_code == 400
    assert client.post("/api/teleop", json={"fx": 1}).status_code == 409          # AUTO: keys refused
    assert client.post("/api/teleop", json={"fx": "x"}).status_code == 400
    r = client.post("/api/control", json={"mode": "manual"}).json()
    assert r["ok"] and r["mode"] == "manual"
    assert wait_for(lambda: client.get("/api/state").json()["control"]["mode"] == "manual", 5)
    assert not client.post("/api/drive", json={"vx": 0.2}).json()["ok"]           # raw jog refused in MANUAL

    a = _truth(client)
    r = _hold_keys(client, 0.6, fx=1, fy=-1, spin=0, speed=0.15)                   # W + D diagonal
    assert r["ok"] and r["cmd"][0] == pytest.approx(0.15 / 2 ** 0.5, abs=1e-3) and r["cmd"][2] == 0.0
    s = wait_for(lambda: _stopped(client), 5)
    assert s is not None, "release did not stop the robot"
    b = s["truth"]
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    c, sn = math.cos(a["yaw"]), math.sin(a["yaw"])
    fwd, left = c * dx + sn * dy, -sn * dx + c * dy
    dyaw = math.degrees(math.remainder(b["yaw"] - a["yaw"], math.tau))
    print(f"diag fwd {fwd:.3f} left {left:.3f} dyaw {dyaw:.2f}")
    assert fwd > 0.02 and left < -0.02 and abs(fwd + left) < 0.5 * abs(fwd), (fwd, left)
    assert abs(dyaw) < 2.0, f"heading drifted {dyaw:.2f} deg while translating"

    # Q: spin CCW. The mock runs faster than real time, so unwrap the yaw while the key is held.
    last, turned, t0 = b["yaw"], 0.0, time.monotonic()
    while time.monotonic() - t0 < 0.4:
        client.post("/api/teleop", json={"fx": 0, "fy": 0, "spin": 1, "spin_speed": 0.5})
        y = _truth(client)["yaw"]
        turned += math.remainder(y - last, math.tau)
        last = y
        time.sleep(0.03)
    client.post("/api/teleop", json={"fx": 0, "fy": 0, "spin": 0})
    s = wait_for(lambda: _stopped(client), 5)
    turned += math.remainder(s["truth"]["yaw"] - last, math.tau)
    print(f"spin turned {math.degrees(turned):.1f} deg")
    assert math.degrees(turned) > 5.0

    r = client.post("/api/control", json={"mode": "auto"}).json()
    assert r["ok"] and r["mode"] == "auto"
    assert client.post("/api/teleop", json={"fx": 0, "fy": 0, "spin": 0}).json()["ok"]  # zero is harmless


def test_manual_pauses_running_mission(client):
    assert client.post("/api/round", json={"seed": 3}).json()["ok"]
    assert client.post("/api/mission", json={"command": "start"}).json()["ok"]
    assert client.post("/api/control", json={"mode": "manual"}).json()["ok"]
    m = wait_for(lambda: (lambda m: m if m["paused"] else None)(client.get("/api/state").json()["mission"]), 5)
    assert m is not None
    e0 = m["elapsed"]
    time.sleep(0.5)
    assert client.get("/api/state").json()["mission"]["elapsed"] == pytest.approx(e0, abs=0.05)   # clock frozen
    r = client.post("/api/control", json={"mode": "auto"}).json()
    assert r["ok"] and "resumed" in r["message"]
    assert wait_for(lambda: client.get("/api/state").json()["mission"]["elapsed"] > e0 + 0.1, 10)
    assert client.post("/api/mission", json={"command": "stop"}).json()["ok"]


def test_estop_zeroes_teleop(client):
    assert client.post("/api/control", json={"mode": "manual"}).json()["ok"]
    client.post("/api/teleop", json={"fx": 1, "speed": 0.1})
    assert client.post("/api/estop", json={"on": True}).json()["ok"]
    assert client.backend.manual.teleop.input(time.monotonic()) == (0.0, 0.0, 0.0)
    r = client.post("/api/teleop", json={"fx": 1}).json()
    assert not r["ok"] and "e-stop" in r["message"]
    assert client.post("/api/estop", json={"on": False}).json()["ok"]
    assert client.post("/api/control", json={"mode": "auto"}).json()["ok"]


def test_firmware_unavailable_on_mock(client):
    r = client.get("/api/firmware").json()
    assert r["available"] is False and "mock" in r["reason"] and not r["running"]
    assert client.post("/api/firmware/flash", json={"source": "build"}).status_code == 409
    assert client.post("/api/firmware/flash", json={"source": "nope"}).status_code == 400


def test_firmware_upload_and_flash(client, tmp_path):
    from test_flash import FAKE, teensy41_hex
    import sys
    fake = tmp_path / "fake_flash.py"
    fake.write_text(FAKE)
    fj = client.app.state.flash
    saved = fj.prefix, fj.override, fj.dir
    fj.prefix, fj.override, fj.dir = [sys.executable, str(fake)], True, tmp_path / "fw"
    try:
        bad = client.post("/api/firmware/hex?name=x.hex", content=b":00000001FE\n")
        assert bad.status_code == 400 and "checksum" in bad.json()["detail"]
        up = client.post("/api/firmware/hex?name=coffee.hex", content=teensy41_hex(256))
        assert up.status_code == 200 and up.json()["hex"]["bytes"] == 256 and "path" not in up.json()["hex"]
        client.post("/api/control", json={"mode": "manual"})
        r = client.post("/api/firmware/flash", json={"source": "hex"}).json()
        assert r["ok"], r
        assert {s["step"] for s in r["safety"]} == {"jog", "teleop", "auto", "stop", "estop"}
        s = client.get("/api/state").json()
        assert s["link"]["estop"] and s["control"]["mode"] == "auto"
        fw = wait_for(lambda: (lambda j: j if not j["running"] else None)(client.get("/api/firmware").json()))
        assert fw and fw["result"] == "ok" and fw["step"] == 7, fw
        assert any(line.startswith("args --yes --hex") for line in fw["log"])
        assert client.get(f"/api/firmware?since={fw['next']}").json()["log"] == []
    finally:
        fj.prefix, fj.override, fj.dir = saved
        client.post("/api/estop", json={"on": False})


def _routine(client):
    return client.get("/api/state").json()["mission"].get("routine")


def test_pose_estimate_and_clear(client):
    assert client.post("/api/mission", json={"command": "reset"}).json()["ok"]
    assert client.post("/api/localization/estimate", json={"x": 9, "y": 1, "yaw_deg": 0}).status_code == 400
    assert client.post("/api/localization/estimate", json={"x": 0.3}).status_code == 400
    r = client.post("/api/localization/estimate", json={"x": 0.3, "y": 1.0, "yaw_deg": 90}).json()
    assert r["ok"], r
    s = wait_for(lambda: (lambda j: j if j["pose"] and j["pose"]["kind"] == "estimate" else None)(
        client.get("/api/state").json()), 10)
    assert s is not None, "the estimate is not shown as the pose"
    assert s["pose"]["x"] == pytest.approx(0.3, abs=0.02) and s["pose"]["y"] == pytest.approx(1.0, abs=0.02)
    assert math.degrees(s["pose"]["yaw"]) == pytest.approx(90, abs=1.0)
    assert s["loc"]["estimate"]["pose"][:2] == pytest.approx([0.3, 1.0])
    assert client.post("/api/localization/estimate", json={"clear": True}).json()["ok"]
    assert wait_for(lambda: client.get("/api/state").json()["pose"] is None, 10)


def test_routine_square_runs_and_reports(client):
    assert client.post("/api/routine", json={"name": "dance"}).status_code == 400
    r = client.post("/api/routine", json={"name": "square", "params": {"side": 0.2, "speed": 0.2}}).json()
    assert r["ok"], r
    busy = client.post("/api/routine", json={"name": "zed_cal"}).json()
    assert not busy["ok"] and "running" in busy["message"]
    rt = wait_for(lambda: (lambda x: x if x and x["status"] != "running" else None)(_routine(client)), 90)
    assert rt is not None and rt["name"] == "square" and rt["status"] == "done", rt
    assert rt["result"]["odom_close_mm"] < 20.0


def test_routine_stop_and_estop(client):
    assert client.post("/api/routine", json={"name": "zed_cal"}).json()["ok"]
    assert wait_for(lambda: (_routine(client) or {}).get("status") == "running", 5)
    assert client.post("/api/mission", json={"command": "stop"}).json()["ok"]
    assert wait_for(lambda: _routine(client)["status"] == "stopped", 5)
    assert client.post("/api/estop", json={"on": True}).json()["ok"]
    assert not client.post("/api/routine", json={"name": "square"}).json()["ok"]
    assert client.post("/api/estop", json={"on": False}).json()["ok"]


def test_zed_calibration_apply(client):
    assert client.post("/api/zed_calibration/apply", json={"x": -0.2, "y": 0.0}).status_code == 400
    assert client.post("/api/zed_calibration/apply", json={"x": -0.2, "y": 0.0, "z": 5}).status_code == 400
    r = client.post("/api/zed_calibration/apply",
                    json={"x": -0.2034, "y": 0.0012, "z": 0.3311, "pitch_deg": 0.4, "yaw_deg": 179.6}).json()
    assert r["ok"], r
    assert {"localization.cam_x", "vision.cam_z", "mission.cam_yaw_deg"} <= set(r["written"])
    assert "mission.cam_x" not in r["written"]                     # mission has no position params
    p = client.get("/api/config").json()["params"]
    assert p["localization"]["cam_x"] == pytest.approx(-0.2034) and p["vision"]["cam_z"] == pytest.approx(0.3311)
    assert p["localization"]["cam_yaw_deg"] == pytest.approx(179.6) and p["mission"]["cam_pitch_deg"] == pytest.approx(0.4)
