"""Field + tree geometry for LARC OPEN (rulebook v1.0, Appendix A and B).

Field frame (metres, right-handed, z up):
  origin = outer corner of the perimeter tape at the processing-zone end,
           on the side of processing sector 1 / cultivation sector 1
  +x     = from the processing zone toward the cultivation zone (3.000 m long)
  +y     = along the processing sectors / trees (3.600 m long)
  yaw 0  = robot facing +x (facing the trees)

Values marked MEASURE are not fixed by the rulebook text. Measure them on a
real tree / field and override them in a config (see load_overrides).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
from pathlib import Path

TAPE = 0.019

# Appendix A, x direction: 750 | 800 | 200 | 800 | 450  (outer edge to outer edge)
FIELD_X = 3.000
FIELD_Y = 3.600
PROCESSING_X_INNER = (TAPE, 0.750 - TAPE)            # 0.019 .. 0.731
CULTIVATION_LINE_X = (3.000 - 0.450, 3.000 - 0.450 + TAPE)  # tape nearest the central area
CULTIVATION_X_INNER = (CULTIVATION_LINE_X[1], FIELD_X - TAPE)

# Appendix A, y direction: cultivation sectors 1174.5 / 1175 / 1174.5 internal
_CULT_INNER = [1.1745, 1.1750, 1.1745]
# processing sectors 697 / 697 / 698 / 697 / 697 internal
_PROC_INNER = [0.697, 0.697, 0.698, 0.697, 0.697]


def _sector_spans(inner_lengths):
    spans, y = [], TAPE
    for length in inner_lengths:
        spans.append((y, y + length))
        y += length + TAPE
    return spans


CULTIVATION_SECTORS_Y = _sector_spans(_CULT_INNER)   # 3 trees
PROCESSING_SECTORS_Y = _sector_spans(_PROC_INNER)    # 5 start/box sectors

# Appendix B, tree front view
ROWS = ("low", "middle", "high")
ROW_SLOTS = {"low": 5, "middle": 6, "high": 5}
# holder TOP-surface heights above the floor
ROW_HOLDER_TOP_Z = {"low": 0.390, "middle": 0.540, "high": 0.690}
HOLDER_WIDTH = 0.040
HOLDER_GAP = 0.080
SLOT_PITCH = HOLDER_WIDTH + HOLDER_GAP               # 0.120 m centre to centre
TREE_BASE_WIDTH = 0.450

BEAN_DIAMETER = 0.042                                 # golf-ball size; MEASURE the printed ones
HOLE_DIAMETER = 0.025
# a sphere resting in the 25 mm hole sits with its centre this far above the holder top
_r, _h = BEAN_DIAMETER / 2, HOLE_DIAMETER / 2
BEAN_CENTER_ABOVE_HOLDER = (_r * _r - _h * _h) ** 0.5  # ~0.0169 m


@dataclass(frozen=True)
class TreeConfig:
    # Rule: tree is "positioned 100 mm from the nearest line to the central area".
    # MEASURE: whether that 100 mm is from the tape's inner edge (assumed) or its centre.
    front_gap_from_line: float = 0.100
    # MEASURE: how far the holders/beans stick out toward the robot from the
    # tree's front face. Positive = toward the central area (-x).
    bean_offset_from_face: float = 0.0
    # MEASURE per venue: lateral error of each tree vs its nominal sector centre.
    y_offsets: tuple = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class FieldConfig:
    tree: TreeConfig = field(default_factory=TreeConfig)


def slot_lateral_offsets(row: str) -> list[float]:
    """Slot centres along the tree, relative to the tree centre, increasing with +y.
    5-slot rows: -0.24 .. +0.24. 6-slot row: -0.30 .. +0.30."""
    n = ROW_SLOTS[row]
    return [(i - (n - 1) / 2) * SLOT_PITCH for i in range(n)]


def tree_center_y(tree: int, cfg: FieldConfig = FieldConfig()) -> float:
    lo, hi = CULTIVATION_SECTORS_Y[tree]
    return (lo + hi) / 2 + cfg.tree.y_offsets[tree]


def tree_front_x(cfg: FieldConfig = FieldConfig()) -> float:
    return CULTIVATION_LINE_X[1] + cfg.tree.front_gap_from_line


def slot_position(tree: int, row: str, slot: int,
                  cfg: FieldConfig = FieldConfig()) -> tuple[float, float, float]:
    """Bean centre (x, y, z) in the field frame. tree 0..2 (increasing y),
    row in ROWS, slot 0..n-1 (increasing y)."""
    if row not in ROW_SLOTS:
        raise ValueError(f"unknown row {row!r}")
    if not 0 <= slot < ROW_SLOTS[row]:
        raise ValueError(f"row {row} has {ROW_SLOTS[row]} slots, got {slot}")
    x = tree_front_x(cfg) - cfg.tree.bean_offset_from_face
    y = tree_center_y(tree, cfg) + slot_lateral_offsets(row)[slot]
    z = ROW_HOLDER_TOP_Z[row] + BEAN_CENTER_ABOVE_HOLDER
    return (x, y, z)


def load_overrides(path: str | Path) -> FieldConfig:
    """JSON like {"tree": {"front_gap_from_line": 0.102, "y_offsets": [0.004, -0.002, 0.0]}}"""
    data = json.loads(Path(path).read_text())
    tree = TreeConfig()
    t = data.get("tree", {})
    if "y_offsets" in t:
        t = {**t, "y_offsets": tuple(t["y_offsets"])}
    return FieldConfig(tree=replace(tree, **t))
