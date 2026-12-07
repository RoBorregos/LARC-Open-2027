from collections import Counter

import pytest

from larc_core.bean_map import BeanMap, Slot, random_draw, COLOR_CLASS
from larc_core.field_geometry import (CULTIVATION_SECTORS_Y, PROCESSING_SECTORS_Y, ROW_SLOTS,
                            SLOT_PITCH, FIELD_Y, slot_lateral_offsets, slot_position)
from larc_core.planner import plan, estimate_seconds


def test_field_spans_add_up():
    assert CULTIVATION_SECTORS_Y[-1][1] + 0.019 == pytest.approx(FIELD_Y)
    assert PROCESSING_SECTORS_Y[-1][1] + 0.019 == pytest.approx(FIELD_Y)


def test_slot_geometry_matches_appendix_b():
    assert SLOT_PITCH == pytest.approx(0.120)
    assert slot_lateral_offsets("low") == pytest.approx([-0.24, -0.12, 0, 0.12, 0.24])
    assert slot_lateral_offsets("middle") == pytest.approx([-0.30, -0.18, -0.06, 0.06, 0.18, 0.30])
    x, y, z = slot_position(1, "low", 2)
    assert y == pytest.approx(1.800)          # middle tree centre
    assert z == pytest.approx(0.390 + 0.0169, abs=1e-3)


@pytest.mark.parametrize("seed", range(200))
def test_random_draw_obeys_table_2(seed):
    m = random_draw(seed)
    assert m.rule_violations() == []
    n = Counter(m.cls(s) for s in m.slots())
    assert sum(n.values()) == 48


def test_rule_check_catches_misclassification():
    m = random_draw(1)
    row = m.trees[0]["high"]
    i = next(i for i, c in enumerate(row) if COLOR_CLASS[c] == "green")
    row[i] = "blue"                            # green read as blue
    assert m.rule_violations()


def test_save_load_roundtrip(tmp_path):
    m = random_draw(3)
    m.save(tmp_path / "r.json")
    assert BeanMap.load(tmp_path / "r.json").trees == m.trees


def test_plan_skips_green_and_minimises_elevator_moves():
    m = random_draw(5)
    wps = plan(m, start_elevator="up")
    assert all(w.expected_class in ("ripe", "overripe") for w in wps)
    assert len(wps) == len(m.pickable())
    levels = [w.elevator for w in wps]
    changes = sum(a != b for a, b in zip(levels, levels[1:]))
    assert changes <= 1
    assert levels[0] == "up"
    for w in wps:
        assert w.box == ("red" if w.expected_class == "ripe" else "blue")
    assert estimate_seconds(wps) > 0


def test_mark_empty_removes_from_plan():
    m = random_draw(9)
    first = plan(m)[0].slot
    m.mark_empty(first)
    assert first not in [w.slot for w in plan(m)]
