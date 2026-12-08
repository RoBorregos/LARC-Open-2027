"""48-slot bean map: load/save, rule validation, and the official random draw.

JSON format (one file per round):
{
  "trees": [                       # tree 0..2, increasing field y
    {"low":    ["green","red","blue","green","black"],     # slot 0..4, increasing y
     "middle": ["red","green","blue","orange","green","black"],
     "high":   ["yellow","red","green","blue","red"]},
    ...
  ]
}
Colors: red, orange, yellow (ripe); blue, black (overripe); green;
"empty" for a slot already picked or knocked off.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import json
from pathlib import Path
import random

from .field_geometry import ROWS, ROW_SLOTS

RIPE_COLORS = ("red", "orange", "yellow")
OVERRIPE_COLORS = ("blue", "black")
GREEN = "green"
EMPTY = "empty"
COLOR_CLASS = {**{c: "ripe" for c in RIPE_COLORS},
               **{c: "overripe" for c in OVERRIPE_COLORS},
               GREEN: "green", EMPTY: "empty"}

# Rulebook Table 2: allowed (green, ripe, overripe) counts per row
ROW_RULES = {
    "high":   [(1, 3, 1)],
    "middle": [(2, 2, 2)],
    "low":    [(2, 1, 2), (3, 1, 1)],
}


@dataclass(frozen=True)
class Slot:
    tree: int
    row: str
    slot: int


class BeanMap:
    def __init__(self, trees: list[dict[str, list[str]]]):
        self.trees = [{row: list(t[row]) for row in ROWS} for t in trees]
        self._check_shape()

    # ---------- io ----------
    @classmethod
    def load(cls, path: str | Path) -> "BeanMap":
        return cls(json.loads(Path(path).read_text())["trees"])

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps({"trees": self.trees}, indent=2))

    # ---------- access ----------
    def color(self, s: Slot) -> str:
        return self.trees[s.tree][s.row][s.slot]

    def cls(self, s: Slot) -> str:
        return COLOR_CLASS[self.color(s)]

    def mark_empty(self, s: Slot) -> None:
        self.trees[s.tree][s.row][s.slot] = EMPTY

    def slots(self):
        for t in range(len(self.trees)):
            for row in ROWS:
                for i in range(ROW_SLOTS[row]):
                    yield Slot(t, row, i)

    def pickable(self):
        return [s for s in self.slots() if self.cls(s) in ("ripe", "overripe")]

    # ---------- validation ----------
    def _check_shape(self):
        if len(self.trees) != 3:
            raise ValueError(f"expected 3 trees, got {len(self.trees)}")
        for t, tree in enumerate(self.trees):
            for row in ROWS:
                if len(tree[row]) != ROW_SLOTS[row]:
                    raise ValueError(f"tree {t} {row}: expected {ROW_SLOTS[row]} slots")
                for c in tree[row]:
                    if c not in COLOR_CLASS:
                        raise ValueError(f"tree {t} {row}: unknown color {c!r}")

    def rule_violations(self) -> list[str]:
        """Rows whose class counts break Table 2. Use on a fresh scan: a violation
        means a misclassification (rescan that row). Ignores maps with 'empty'."""
        problems = []
        for t, tree in enumerate(self.trees):
            for row in ROWS:
                c = Counter(COLOR_CLASS[x] for x in tree[row])
                if c["empty"]:
                    continue
                got = (c["green"], c["ripe"], c["overripe"])
                if got not in ROW_RULES[row]:
                    problems.append(f"tree {t} {row}: (green,ripe,overripe)={got}, "
                                    f"allowed {ROW_RULES[row]}")
        return problems

    def summary(self) -> str:
        sym = {"ripe": "R", "overripe": "O", "green": "g", "empty": "."}
        lines = []
        for row in reversed(ROWS):
            parts = []
            for tree in self.trees:
                cells = " ".join(sym[COLOR_CLASS[c]] for c in tree[row])
                parts.append(cells.center(11))
            lines.append(f"{row:>6} | " + " | ".join(parts))
        n = Counter(self.cls(s) for s in self.slots())
        lines.append(f"ripe={n['ripe']} overripe={n['overripe']} green={n['green']} "
                     f"max score={7 * n['ripe'] + 5 * n['overripe']}")
        return "\n".join(lines)


def random_draw(seed: int | None = None) -> BeanMap:
    """Reproduces the judges' draw: Table 2 counts per row, shuffled positions,
    random color within each class. The low row's two options are 50/50 (the
    rulebook doesn't give their odds)."""
    rng = random.Random(seed)
    trees = []
    for _ in range(3):
        tree = {}
        for row in ROWS:
            g, r, o = rng.choice(ROW_RULES[row])
            beans = ([GREEN] * g
                     + [rng.choice(RIPE_COLORS) for _ in range(r)]
                     + [rng.choice(OVERRIPE_COLORS) for _ in range(o)])
            rng.shuffle(beans)
            tree[row] = beans
        trees.append(tree)
    return BeanMap(trees)
