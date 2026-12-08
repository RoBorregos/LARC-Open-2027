"""Pick planner: turns a BeanMap into an ordered list of pick waypoints.

Strategy:
- Skip green and empty slots.
- Group picks by elevator level, because each elevator move costs ~9 s open loop.
  Visit levels starting from the current one, so there's one move per level change.
- Within a level, sweep the trees along y in a serpentine: the direction
  alternates per level so the robot never drives back empty.
- Every waypoint carries the expected color, so the pick-time HSV check can
  skip the bean if what it sees doesn't match.
"""
from __future__ import annotations

from dataclasses import dataclass, field, asdict

from .bean_map import BeanMap, Slot
from .field_geometry import FieldConfig, slot_position


@dataclass(frozen=True)
class RobotConfig:
    # row -> (elevator level, intake name). MEASURE / set to match the real robot.
    row_access: dict = field(default_factory=lambda: {
        "low":    ("down", "lower"),
        "middle": ("up", "lower"),
        "high":   ("up", "upper"),
    })
    # intake mouth position in the robot frame (x forward, y left), metres
    intake_offset: dict = field(default_factory=lambda: {
        "lower": (0.20, 0.0),
        "upper": (0.20, 0.0),
    })
    standoff: float = 0.0                 # extra clearance in front of the bean
    elevator_move_s: float = 9.0          # StateMachineConfig.h kElevatorUpMs
    travel_speed: float = 0.15            # Beans::kVelocity
    pick_s: float = 1.5                   # MEASURE: stop + flap + settle per bean
    ripe_door: str = "red"
    overripe_door: str = "blue"


@dataclass
class Waypoint:
    slot: Slot
    expected_color: str
    expected_class: str
    elevator: str
    intake: str
    robot_x: float
    robot_y: float
    robot_yaw: float
    box: str


def _waypoint(m: BeanMap, s: Slot, fc: FieldConfig, rc: RobotConfig) -> Waypoint:
    bx, by, _ = slot_position(s.tree, s.row, s.slot, fc)
    elevator, intake = rc.row_access[s.row]
    ox, oy = rc.intake_offset[intake]
    cls = m.cls(s)
    # robot faces +x (yaw 0), so robot frame x = field x, robot frame y (left) = field y
    return Waypoint(s, m.color(s), cls, elevator, intake,
                    robot_x=bx - ox - rc.standoff, robot_y=by - oy, robot_yaw=0.0,
                    box=rc.ripe_door if cls == "ripe" else rc.overripe_door)


def plan(m: BeanMap, fc: FieldConfig = FieldConfig(), rc: RobotConfig = RobotConfig(),
         start_elevator: str = "up", start_y: float | None = None) -> list[Waypoint]:
    wps = [_waypoint(m, s, fc, rc) for s in m.pickable()]
    levels = sorted({w.elevator for w in wps}, key=lambda lv: lv != start_elevator)
    out, ascending = [], True
    if start_y is not None and wps:
        # start the first sweep from the end nearest the robot
        ys = [w.robot_y for w in wps]
        ascending = abs(start_y - min(ys)) <= abs(start_y - max(ys))
    for lv in levels:
        group = sorted((w for w in wps if w.elevator == lv),
                       key=lambda w: (w.robot_y, w.intake), reverse=not ascending)
        out.extend(group)
        ascending = not ascending
    return out


def estimate_seconds(wps: list[Waypoint], rc: RobotConfig = RobotConfig(),
                     start_elevator: str = "up") -> float:
    t, lv, y = 0.0, start_elevator, None
    for w in wps:
        if w.elevator != lv:
            t += rc.elevator_move_s
            lv = w.elevator
        if y is not None:
            t += abs(w.robot_y - y) / rc.travel_speed
        t += rc.pick_s
        y = w.robot_y
    return t


def to_dicts(wps: list[Waypoint]) -> list[dict]:
    return [{**asdict(w), "slot": asdict(w.slot)} for w in wps]
