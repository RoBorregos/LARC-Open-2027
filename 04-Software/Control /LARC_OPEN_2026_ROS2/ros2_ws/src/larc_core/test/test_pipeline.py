"""End-to-end sim: MuJoCo world + AI/classical perception + EKF + mission, headless.

test_smoke runs ~40 s of sim (init + first picks); the slow tests run whole rounds:
    pytest -m slow test/test_pipeline.py
"""
import pytest

pytest.importorskip("mujoco")

from larc_core.pipeline import Pipeline, PipelineConfig  # noqa: E402
from larc_core.sim_world import SimConfig                # noqa: E402


def _run(seed=3, max_time=40.0, detector="ai", link_drop=None, robot="full"):
    cfg = PipelineConfig(sim=SimConfig(seed=seed, robot=robot, link_drop=link_drop), detector=detector)
    p = Pipeline(cfg)
    try:
        return p.run(max_time)
    finally:
        p.close()


def test_smoke_init_and_tracking():
    r = _run(max_time=40.0)
    assert r["init_ok"], r["init"]
    assert r["track_rms_mm"] < 15.0, r["track_rms_mm"]
    assert r["loc_stats"]["fixes"] > 50
    assert sum(r["violations"].values()) == 0
    assert r["mission_state"] in ("TO_TREES", "PICK")


@pytest.mark.slow
def test_full_round_scores():
    r = _run(max_time=None)
    assert r["init_ok"] and r["mission_state"] == "DONE"
    assert r["picks_ok"] == r["picks_attempted"] and r["picks_ok"] >= 25
    assert sum(r["violations"].values()) == 0
    assert r["score"]["points"] >= 150
    assert r["mission_score_estimate"] == r["score"]["points"]


@pytest.mark.slow
def test_link_drop_deposits_then_resumes():
    """the design review: a critical fault must end in a deposit, never a STOP with beans on board."""
    r = _run(max_time=None, link_drop=(60.0, 63.0))
    ev = [e[1] for e in r["mission_events"]]
    i_fault = next(i for i, e in enumerate(ev) if e.startswith("FAULT link"))
    i_dep = next(i for i, e in enumerate(ev) if e.startswith("deposit") and i > i_fault)
    assert i_dep > i_fault
    assert any(e.startswith("resume after recovered fault") for e in ev[i_dep:])
    assert r["mission_state"] == "DONE"
    assert sum(r["violations"].values()) == 0
    assert r["score"]["points"] >= 150
