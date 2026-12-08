"""Robot tests (MissionCore routines), the ZED position calibration maths and the operator pose estimate.

The pure-numpy tests run on synthetic ZED SDK tracks; the pipeline tests drive the MuJoCo robot with
the rear, level ZED (yaw 180). The whole game path is `-m slow`.
"""
import math

import numpy as np
import pytest

from larc_core import zed_calib
from larc_core.localization import LocalizationConfig, LocalizationCore
from larc_core.localizer import se2_between
from larc_core.mission import MissionConfig, MissionCore, Observation, RoundInfo


def _rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def _track(p=(-0.19, 0.0), z=0.35, mount_deg=180.0, world=(0.37, -1.2, 0.9), rate=0.5, turns=1.25,
           wander=(0.002, -0.001), centers=((0.0, 0.0), (0.0, 0.0)), drive=0.3, noise=0.0005, seed=0):
    """Synthetic run of the zed_cal routine: the ZED SDK pose of the camera centre in its own world frame
    (offset + rotated from the odometry frame) while the robot spins CCW, CW, then drives forward / back.
    centers: per spin direction, the body point the robot really turns about (the encoders don't see it);
    wander: a slow drift of the whole robot during the spins (m/s), also unseen."""
    rng = np.random.default_rng(seed)
    mount = math.radians(mount_deg)
    wx, wy, wth = world
    Rw = _rot(wth)
    p = np.asarray(p, float)
    out, t, dt = [], 0.0, 1 / 30
    robot = np.zeros(3)                          # truth in the odometry frame

    def emit(phase, odom):
        cam_xy = robot[:2] + _rot(robot[2]) @ p
        w = np.array([wx, wy]) + Rw @ cam_xy + rng.normal(0, noise, 2)
        yaw = wth + robot[2] + mount + rng.normal(0, math.radians(0.03))
        out.append({"t": t, "phase": phase, "odom": None if odom is None else tuple(odom),
                    "cam": (w[0], w[1], z + rng.normal(0, noise), math.atan2(math.sin(yaw), math.cos(yaw)),
                            math.radians(0.2), math.radians(-0.1))})

    total = 2 * math.pi * turns
    for k, (phase, sign) in enumerate((("ccw", 1.0), ("cw", -1.0))):
        c = np.asarray(centers[k], float)
        pivot = robot[:2] + _rot(robot[2]) @ c   # fixed world point the robot turns about
        th0, turned, t0 = robot[2], 0.0, t
        while turned < total:
            t += dt
            turned += rate * dt
            robot[2] = th0 + sign * turned
            robot[:2] = pivot - _rot(robot[2]) @ c + np.asarray(wander) * (t - t0)
            emit(phase, (0.0, 0.0, robot[2]))    # encoders: turning on the spot
    odom = np.array([0.0, 0.0, robot[2]])
    for phase, sign in (("fwd", 1.0), ("back", -1.0)):
        done = 0.0
        while done < drive:
            t += dt
            step = min(0.2 * dt, drive - done)
            done += step
            d = _rot(robot[2]) @ np.array([sign * step, 0.0])
            robot[:2] += d
            odom[:2] += d
            emit(phase, odom)
    return out


def test_zed_calib_recovers_rear_mount():
    r = zed_calib.calibrate(_track())
    assert abs(r["x"] + 0.19) < 0.002 and abs(r["y"]) < 0.002, r
    assert abs(r["z"] - 0.35) < 0.001
    assert abs(((r["yaw_deg"] - 180.0) + 180) % 360 - 180) < 0.5 and r["yaw_measured"]
    assert abs(r["pitch_deg"] - 0.2) < 0.05 and abs(r["roll_deg"] + 0.1) < 0.05
    assert r["spread_mm"] < 3.0 and r["residual_mm"] < 2.0
    assert r["ok"] and not r["warnings"]


def test_zed_calib_assume_centered_and_offset_mount():
    r = zed_calib.calibrate(_track(p=(-0.21, 0.03), mount_deg=175.0), mount_yaw_deg=180.0)
    assert abs(r["x"] + 0.21) < 0.002 and abs(r["y"] - 0.03) < 0.002
    assert abs(r["yaw_deg"] - 175.0) < 0.5                     # the drive measures it, not the nominal
    rc = zed_calib.calibrate(_track(), assume_centered=True)
    assert rc["y"] == 0.0 and abs(rc["x"] + 0.19) < 0.002


def test_zed_calib_flags_direction_dependent_slip():
    """The robot turns about a different point each way: the two spins disagree and the result says so."""
    r = zed_calib.calibrate(_track(centers=((0.02, 0.0), (-0.02, 0.0))))
    assert r["spread_mm"] > 15.0
    assert not r["ok"] and any("CCW and CW" in w for w in r["warnings"])


def test_zed_calib_warns_without_floor_alignment_and_short_spin():
    r = zed_calib.calibrate(_track(z=0.0, turns=0.75), mount_yaw_deg=180.0)
    assert any("floor" in w for w in r["warnings"])
    with pytest.raises(ValueError):
        zed_calib.calibrate([s for s in _track() if s["phase"] in ("fwd", "back")])


def test_operator_estimate_dead_reckons_and_clears():
    core = LocalizationCore(LocalizationConfig())
    assert core.estimate is None
    core.set_estimate(0.0, [0.3, 1.2, math.pi / 2])
    core.predict(0.1, 0.1, 0.0, 0.0, 0.1, False)              # 10 cm forward = +y on the field
    assert np.allclose(core.pose(), [0.3, 1.3, math.pi / 2], atol=1e-9)
    assert np.allclose(np.sqrt(np.diag(core.cov()))[:2], [0.08, 0.08])
    assert core.status()["estimate"]["pose"] == pytest.approx([0.3, 1.2, math.pi / 2])
    core.begin_init(0.2)                                       # the scan keeps (and rebases) the estimate
    assert core.estimate is not None and np.allclose(core.estimate["pose"], [0.3, 1.3, math.pi / 2])
    core.clear_estimate()
    assert core.status()["estimate"] is None


def test_routine_validation_and_stop():
    m = MissionCore(MissionConfig())
    with pytest.raises(ValueError):
        m.start_routine("dance", 0.0)
    with pytest.raises(ValueError):
        m.start_routine("game_path", 0.0)                      # needs the round
    m.start_routine("square", 5.0, {"side": 0.4})
    assert m.events[0] == (0.0, "test square started")
    assert m.status()["routine"]["status"] == "running"
    m.stop()
    assert m.routine["status"] == "stopped" and m._gen is None


def test_square_fails_without_odometry():
    m = MissionCore(MissionConfig())
    m.start_routine("square", 0.0)
    for i in range(200):
        m.step(Observation(0.02 * i))
        if m._gen is None:
            break
    assert m.routine["status"] == "failed" and "odometry" in m.routine["result"]["error"]


# ---------------------------------------------------------------------- MuJoCo pipeline
try:
    import mujoco  # noqa: F401
    HAS_MUJOCO = True
except ImportError:
    HAS_MUJOCO = False
needs_sim = pytest.mark.skipif(not HAS_MUJOCO, reason="mujoco not installed")


@pytest.fixture
def pipeline():
    from larc_core.pipeline import Pipeline, PipelineConfig
    from larc_core.sim_world import SimConfig
    pl = Pipeline(PipelineConfig(sim=SimConfig(seed=5, max_time=1e9), detector="classical"))
    for _ in range(100):
        pl.tick()
    yield pl
    pl.close()


def _run(pl, name, params=None, t_max=300.0, until=None):
    rnd = RoundInfo.from_dict(pl.world.round_info())
    pl.mission.start_routine(name, pl.t, params or {}, rnd)
    while pl.mission._gen is not None and pl.t < t_max:
        pl.tick()
        if until is not None and until(pl):
            break
    return pl.mission.routine


@needs_sim
def test_square_routine_closes_on_odometry(pipeline):
    tr0 = pipeline.world.truth.pose.copy()
    r = _run(pipeline, "square", {"side": 0.3, "speed": 0.2})
    assert r["status"] == "done", r
    res = r["result"]
    assert res["odom_close_mm"] < 15.0 and res["max_heading_err_deg"] < 1.0
    assert len(res["corners"]) == 4
    d = se2_between(tr0, pipeline.world.truth.pose)
    assert 1000 * math.hypot(d[0], d[1]) < 30.0 and abs(math.degrees(d[2])) < 1.0


@needs_sim
def test_zed_cal_routine_measures_the_rear_zed(pipeline):
    r = _run(pipeline, "zed_cal")
    assert r["status"] == "done", r
    res, sim = r["result"], pipeline.cfg.sim
    assert abs(res["x"] - sim.cam_x) < 0.005 and abs(res["y"] - sim.cam_y) < 0.005, res
    assert abs(res["z"] - sim.cam_height) < 0.006
    assert abs(res["yaw_deg"] - 180.0) < 1.0 and res["yaw_measured"]


@needs_sim
def test_init_from_operator_estimate_with_rear_camera(pipeline):
    """Set pose (a few cm / degrees off), then the game path's init scan locks on around it."""
    truth = pipeline.world.truth.pose
    pipeline.loc.set_estimate(pipeline.t, truth + np.array([0.03, -0.04, math.radians(3)]))
    _run(pipeline, "game_path", t_max=pipeline.t + 60.0, until=lambda p: p.loc.initialized)
    loc = pipeline.loc
    assert loc.initialized and loc.init_info["from_estimate"]
    err = loc.pose() - pipeline.world.truth.pose
    assert math.hypot(err[0], err[1]) < 0.02 and abs(math.degrees(err[2])) < 1.5
    assert loc.estimate is None                                # consumed by the init


@needs_sim
@pytest.mark.slow
def test_game_path_visits_every_pick_pose(pipeline):
    r = _run(pipeline, "game_path", t_max=600.0)
    assert r["status"] == "done", r["status"]
    res = r["result"]
    assert res["visited"] == res["waypoints"] > 20
    assert res["reached"] >= res["waypoints"] - 1
    assert res["max_sd_mm"] < 20.0
    assert res["boxes"]
    assert sum(pipeline.world.violations.values()) == 0
