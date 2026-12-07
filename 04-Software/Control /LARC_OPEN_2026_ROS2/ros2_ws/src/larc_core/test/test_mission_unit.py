"""Mission state-machine rules from the design review, tested without the simulator."""
import numpy as np
import pytest

from larc_core.mission import MissionConfig, MissionCore, Observation, _Abort


def _m():
    m = MissionCore(MissionConfig())
    m.t0 = 0.0
    return m


def test_green_veto_uses_all_candidates_of_that_intake():
    m = _m()
    m.obs = Observation(1.0, bean_candidates=[
        {"intake": "lower", "color": "red", "dy": 0.0},
        {"intake": "upper", "color": "green", "dy": 0.02},
        {"intake": "upper", "color": "red", "dy": 0.0}])
    assert m._green_veto("upper")                    # neighbour green inside the gate
    assert m._green_veto("lower") is None            # the green one is at the other intake
    m.obs = Observation(1.0, bean_candidates=[{"intake": "upper", "color": "green", "dy": 0.09}])
    assert m._green_veto("upper") is None            # outside the capture gate


def test_fault_needs_grace_then_aborts_to_deposit():
    m = _m()
    m.step(Observation(0.0, faults={"link"}))
    m.step(Observation(0.3, faults={"link"}))
    assert m.critical_fault() is None
    m.step(Observation(0.6, faults={"link"}))
    assert m.critical_fault() == "link"
    with pytest.raises(_Abort):
        m._check_abort()
    assert m.abort_reason == "link"
    assert m.state != "STOPPED"                       # a fault never parks the robot


def test_fault_clears_when_gone():
    m = _m()
    m.step(Observation(0.0, faults={"camera"}))
    m.step(Observation(0.4, faults=set()))
    m.step(Observation(1.0, faults={"camera"}))
    assert m.critical_fault() is None


def test_localization_lost_is_a_fault():
    m = _m()
    for t in (0.0, 0.6):
        m.step(Observation(t, loc_state="tracking", pose_sd=np.array([0.10, 0.02, 0.05])))
    assert m.critical_fault() == "localization"


def test_out_of_time_aborts():
    m = _m()
    m.obs = Observation(m.cfg.max_time - m.cfg.return_reserve_s + 1.0)
    with pytest.raises(_Abort):
        m._check_abort()
    assert m.abort_reason == "time"


def test_flap_hold_is_distance_based():
    m = _m()
    m.act["upper"] = True
    m._flap_origin = np.array([1.0, 1.0, 10.0])
    m.obs = Observation(1.0, pose=np.array([1.005, 1.0, 0.0]))
    m._flap_logic()
    assert m.act["upper"]                             # moved 5 mm < 12 mm: keep holding
    m.obs = Observation(1.1, pose=np.array([1.02, 1.0, 0.0]))
    m._flap_logic()
    assert not m.act["upper"] and m._flap_origin is None


def test_separator_confirms_then_routes_with_sorting_table():
    m = _m()
    cmds = [m.step(Observation(t, separator_colors=["red"])) for t in (0.00, 0.03)]
    assert cmds[0].separator == "neutral" and cmds[1].separator == m.sort.side_for_color("red")
    assert m.held["ripe"] == 1
    m.step(Observation(0.06, separator_colors=["green"]))
    assert m.held["green"] == 0                       # needs N frames + an empty gap first


def test_operator_stop_parks_actuators():
    m = _m()
    m.act["doors"]["benefit1"] = True
    m.stop()
    assert m.state == "STOPPED" and not any(m.act["doors"].values())


def _counting_mission():
    """A MissionCore driving a stand-in coroutine that yields its own mission-clock elapsed time."""
    m = _m()
    m.steps = 0

    def gen():
        while True:
            m.steps += 1
            if m.elapsed > 3.0:                       # a goto timeout measured on the mission clock
                m.state = "TIMEOUT"
            yield (0.2, 0.0, 0.0)
    m._gen = gen()
    return m


def test_manual_pause_freezes_coroutine_and_clock():
    m = _counting_mission()
    for t in np.arange(0.0, 1.0, 0.1):
        assert m.step(Observation(float(t))).vx == pytest.approx(0.2)
    steps = m.steps
    m.paused = True
    for t in np.arange(1.0, 11.0, 0.1):                # 10 s of manual driving
        c = m.step(Observation(float(t)))
        assert c.vx == 0.0 and c.wz == 0.0            # the mission does not command motion
    assert m.steps == steps, "coroutine advanced while paused"
    assert m.elapsed == pytest.approx(1.0, abs=0.11)  # clock frozen
    assert m.status()["paused"]
    m.paused = False
    m.step(Observation(11.0))
    m.step(Observation(11.5))
    assert m.elapsed == pytest.approx(1.5, abs=0.11)  # 10 s pause excluded
    assert m.state != "TIMEOUT" and m.steps == steps + 2
    assert m.status()["paused_s"] == pytest.approx(10.0, abs=0.11)


def test_pause_survives_reset():
    m = _m()
    m.paused = True
    m.reset()
    assert m.paused                                    # the owner (manual mode) clears it, not reset()
