"""Static field geometry for the dashboard map (metres, field frame: x from the processing area
toward the trees, y left to right seen from the processing area). Pure larc_core, no ROS."""
from __future__ import annotations

from larc_core.bean_map import COLOR_CLASS
from larc_core.field_geometry import (CULTIVATION_LINE_X, CULTIVATION_SECTORS_Y, FIELD_X, FIELD_Y,
                                      PROCESSING_SECTORS_Y, PROCESSING_X_INNER, ROW_SLOTS, ROWS, slot_position)
from larc_core.world import SIM_FIELD, box_rect, pool_rect, processing_center, tape_rects, tree_base_rect


def _rect(r):
    x0, x1, y0, y1 = r
    return {"x0": x0, "x1": x1, "y0": y0, "y1": y1}


def slots():
    """The 48 bean slots: [{tree, row, i, x, y, z}]."""
    out = []
    for t in range(3):
        for row in ROWS:
            for i in range(ROW_SLOTS[row]):
                x, y, z = slot_position(t, row, i, SIM_FIELD)
                out.append({"tree": t, "row": row, "i": i, "x": x, "y": y, "z": z})
    return out


def geometry() -> dict:
    return {
        "size": [FIELD_X, FIELD_Y],
        "tape": [_rect(r) for r in tape_rects()],
        "processing_x": list(PROCESSING_X_INNER),
        "cultivation_x": list(CULTIVATION_LINE_X),
        "sectors": [{"i": i, "y0": lo, "y1": hi, "center": processing_center(i)}
                    for i, (lo, hi) in enumerate(PROCESSING_SECTORS_Y)],
        "tree_sectors": [{"i": i, "y0": lo, "y1": hi} for i, (lo, hi) in enumerate(CULTIVATION_SECTORS_Y)],
        "trees": [_rect(tree_base_rect(t)) for t in range(3)],
        "pools": [_rect(pool_rect(s)) for s in range(5)],
        "boxes": [_rect(box_rect(s)) for s in range(5)],
        "slots": slots(),
        "color_class": dict(COLOR_CLASS),
    }
