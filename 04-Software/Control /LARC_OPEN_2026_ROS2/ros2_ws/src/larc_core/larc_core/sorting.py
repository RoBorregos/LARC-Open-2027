"""Bean sorting: ONE table from bean class to separator side, compartment, door servo and box.

design-review finding 1: the original chain had three disagreeing pieces - the xpgm separator
(warm -> LEFT), model mode (blue/black -> LEFT) and kSwapBenefitDoors = true in the firmware.
Here nothing is inverted anywhere else: the firmware drives servos by *physical* name, the
mission asks for "open the door of box red", and this table (config/sorting.yaml) is the only
place that says what that means. Verify it once on the real robot with the WebUI sorting
self-test (Component Tests -> Sorting), then never touch it.

Conventions (robot frame, as seen standing BEHIND the robot looking forward):
  separator side "left"  = towards +y = SeparatorConfig kSepLeft  (57 deg)
  separator side "right" = towards -y = SeparatorConfig kSepRight (148 deg)
  door "benefit1" = PCA9685 ch1, door "benefit2" = PCA9685 ch2 (pins.h)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from .bean_map import COLOR_CLASS

SEPARATOR_SIDES = ("left", "right")
DOORS = ("benefit1", "benefit2")


@dataclass
class SortingTable:
    class_box: dict = field(default_factory=lambda: {"ripe": "red", "overripe": "blue"})
    class_side: dict = field(default_factory=lambda: {"ripe": "left", "overripe": "right"})
    # pins.h labels benefit1 "left, seen from the front" = robot RIGHT from behind. VERIFY.
    side_door: dict = field(default_factory=lambda: {"left": "benefit2", "right": "benefit1"})
    verified: bool = False          # set true after the on-robot self-test passed

    def __post_init__(self):
        self.validate()

    def validate(self):
        if set(self.class_box) != {"ripe", "overripe"} or set(self.class_box.values()) != {"red", "blue"}:
            raise ValueError("class_box must map ripe/overripe onto red/blue, one each")
        if set(self.class_side) != {"ripe", "overripe"} or set(self.class_side.values()) != set(SEPARATOR_SIDES):
            raise ValueError("class_side must map ripe/overripe onto left/right, one each")
        if set(self.side_door) != set(SEPARATOR_SIDES) or set(self.side_door.values()) != set(DOORS):
            raise ValueError("side_door must map left/right onto benefit1/benefit2, one each")

    # ---- forward chain
    def side_for_color(self, color: str) -> str:
        """Separator position for a detected bean colour: 'left'/'right', or 'neutral' for
        green / unknown (never send a green bean into a scoring compartment)."""
        cls = COLOR_CLASS.get(color, "unknown")
        return self.class_side.get(cls, "neutral")

    def side_for_class(self, cls: str) -> str:
        return self.class_side.get(cls, "neutral")

    def door_for_box(self, box: str) -> str:
        cls = {v: k for k, v in self.class_box.items()}[box]
        return self.side_door[self.class_side[cls]]

    def class_for_box(self, box: str) -> str:
        return {v: k for k, v in self.class_box.items()}[box]

    def box_for_class(self, cls: str) -> str:
        return self.class_box[cls]

    def chain(self) -> list[dict]:
        """Human-readable chain for the WebUI and the docs."""
        out = []
        for cls in ("ripe", "overripe"):
            side = self.class_side[cls]
            out.append({"class": cls, "separator": side, "door": self.side_door[side], "box": self.class_box[cls]})
        return out

    # ---- io
    @classmethod
    def from_dict(cls, d: dict) -> "SortingTable":
        d = d.get("sorting", d)
        return cls(class_box=dict(d["class_box"]), class_side=dict(d["class_side"]),
                   side_door=dict(d["side_door"]), verified=bool(d.get("verified", False)))

    def to_dict(self) -> dict:
        return {"class_box": dict(self.class_box), "class_side": dict(self.class_side),
                "side_door": dict(self.side_door), "verified": self.verified}

    @classmethod
    def load(cls, path: str | Path) -> "SortingTable":
        import yaml
        return cls.from_dict(yaml.safe_load(Path(path).read_text()))
