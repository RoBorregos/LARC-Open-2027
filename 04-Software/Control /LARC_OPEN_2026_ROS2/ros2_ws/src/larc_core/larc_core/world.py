"""Field layout (Appendix A), the per-round draw (rules section 7), and the tape line map."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import math
import random
import sys


from .field_geometry import (TAPE, FIELD_X, FIELD_Y, PROCESSING_X_INNER, CULTIVATION_LINE_X,  # noqa: E402
                            PROCESSING_SECTORS_Y, CULTIVATION_SECTORS_Y, FieldConfig, TreeConfig,
                            tree_center_y, tree_front_x)
from .bean_map import BeanMap, random_draw  # noqa: E402

# Sim tree model: beans sit 40 mm in front of the tree's front face (holders stick out).
# MEASURE on a real tree and keep this in sync with the robot's config.
SIM_FIELD = FieldConfig(tree=TreeConfig(bean_offset_from_face=0.040))

POOL_X = (1.55, 1.75)          # 200 mm pool column (Appendix A: 750 | 800 | 200 | 800 | 450)
POOL_SECTION = 0.72            # five 720 mm sections along y
BOX_SIZE = 0.45
BOX_HEIGHT = 0.09
POOL_HEIGHT = 0.09
TREE_BASE = dict(width=0.450, height=0.150)
TREE_TRUNK = dict(width=0.210, z=(0.150, 0.300))
TREE_CANOPY = dict(width=0.860, z=(0.300, 0.880))
TREE_THICKNESS = 0.018


def processing_center(sector: int) -> tuple[float, float]:
    lo, hi = PROCESSING_SECTORS_Y[sector]
    return ((PROCESSING_X_INNER[0] + PROCESSING_X_INNER[1]) / 2, (lo + hi) / 2)


def pool_rect(section: int):
    return (POOL_X[0], POOL_X[1], section * POOL_SECTION, (section + 1) * POOL_SECTION)


def box_rect(sector: int):
    cx, cy = processing_center(sector)
    h = BOX_SIZE / 2
    return (cx - h, cx + h, cy - h, cy + h)


def tree_base_rect(tree: int, cfg: FieldConfig = SIM_FIELD):
    fx = tree_front_x(cfg)
    cy = tree_center_y(tree, cfg)
    h = TREE_BASE["width"] / 2
    return (fx, fx + TREE_THICKNESS, cy - h, cy + h)


def tape_rects():
    """All tape strips as (x0, x1, y0, y1), outer edges."""
    T = TAPE
    r = [(0, FIELD_X, 0, T), (0, FIELD_X, FIELD_Y - T, FIELD_Y),
         (0, T, 0, FIELD_Y), (FIELD_X - T, FIELD_X, 0, FIELD_Y)]
    r.append((PROCESSING_X_INNER[1], PROCESSING_X_INNER[1] + T, 0, FIELD_Y))
    r.append((CULTIVATION_LINE_X[0], CULTIVATION_LINE_X[1], 0, FIELD_Y))
    for _, hi in PROCESSING_SECTORS_Y[:-1]:
        r.append((0, PROCESSING_X_INNER[1] + T, hi, hi + T))
    for _, hi in CULTIVATION_SECTORS_Y[:-1]:
        r.append((CULTIVATION_LINE_X[0], FIELD_X, hi, hi + T))
    return r


def centerline_segments():
    """Tape centre lines: list of ('v', x, y0, y1) or ('h', y, x0, x1)."""
    segs = []
    for x0, x1, y0, y1 in tape_rects():
        if (x1 - x0) < (y1 - y0):
            segs.append(("v", (x0 + x1) / 2, y0, y1))
        else:
            segs.append(("h", (y0 + y1) / 2, x0, x1))
    return segs


def perimeter_inner_edges():
    """Inner edges of the perimeter tape (canvas side): one-sided detections land here."""
    T = TAPE
    return [("v", T, T, FIELD_Y - T), ("v", FIELD_X - T, T, FIELD_Y - T),
            ("h", T, T, FIELD_X - T), ("h", FIELD_Y - T, T, FIELD_X - T)]


@dataclass
class Round:
    seed: int
    beans: BeanMap
    start_sector: int
    box_sectors: dict          # {"red": i, "blue": j}
    pools: list                # pool section indices (0, 1 or 2 of them)
    start_pose: tuple          # true (x, y, yaw) where the team placed the robot
    lighting: float = 1.0
    extras: dict = field(default_factory=dict)


def draw_round(seed: int, place_noise=0.03, yaw_noise_deg=2.0) -> Round:
    rng = random.Random(seed)
    start, red, blue = rng.sample(range(5), 3)
    pools = []
    a = rng.randint(1, 6)
    if a != 6:
        pools.append(a - 1)
    b = rng.randint(1, 6)
    if b != 6 and (b - 1) not in pools:
        pools.append(b - 1)
    cx, cy = processing_center(start)
    pose = (cx + rng.uniform(-place_noise, place_noise),
            cy + rng.uniform(-place_noise, place_noise),
            math.radians(rng.uniform(-yaw_noise_deg, yaw_noise_deg)))
    return Round(seed=seed, beans=random_draw(seed), start_sector=start,
                 box_sectors={"red": red, "blue": blue}, pools=pools,
                 start_pose=pose, lighting=rng.uniform(0.6, 1.0))


def base_contact_segments(cfg: FieldConfig = SIM_FIELD):
    """Floor-contact line of each tree base's front face."""
    fx, h = tree_front_x(cfg), TREE_BASE["width"] / 2
    return [("v", fx, tree_center_y(t, cfg) - h, tree_center_y(t, cfg) + h) for t in range(3)]


def base_corner_stubs(cfg: FieldConfig = SIM_FIELD):
    """Short lines through the bases' front corners, across x: a detected corner constrains y."""
    fx, h = tree_front_x(cfg), TREE_BASE["width"] / 2
    return [("h", tree_center_y(t, cfg) + k * h, fx - 0.03, fx + 0.03) for t in range(3) for k in (-1, 1)]
