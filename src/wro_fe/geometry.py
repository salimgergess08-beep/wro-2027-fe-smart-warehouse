"""2-D geometry helpers and the conversion of field objects (rack units, workbench places) to
robot targets. Field frame: see config/field.yaml (x across the rows, y along them)."""
from __future__ import annotations

import math
from dataclasses import dataclass


def wrap_deg(a: float) -> float:
    """Wrap an angle to (-180, 180]."""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    th: float = 0.0          # heading in degrees, 0 = +x, 90 = +y

    def dist(self, o: "Pose") -> float:
        return math.hypot(o.x - self.x, o.y - self.y)

    def bearing_to(self, o: "Pose") -> float:
        return math.degrees(math.atan2(o.y - self.y, o.x - self.x))

    def to_local(self, x: float, y: float) -> tuple[float, float]:
        """World point -> robot frame (x forward, y left)."""
        c, s = math.cos(math.radians(self.th)), math.sin(math.radians(self.th))
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy

    def to_world(self, fx: float, ly: float) -> tuple[float, float]:
        """Robot-frame point (forward, left) -> world."""
        c, s = math.cos(math.radians(self.th)), math.sin(math.radians(self.th))
        return self.x + c * fx - s * ly, self.y + s * fx + c * ly

    def forward(self, d: float) -> "Pose":
        r = math.radians(self.th)
        return Pose(self.x + d * math.cos(r), self.y + d * math.sin(r), self.th)


@dataclass
class SlotTarget:
    """Where the fork must go: the centre of a box's front face and the support height."""
    name: str
    face_x: float
    face_y: float
    approach_heading: float  # robot heading when facing the slot
    support_mm: float        # height of the surface the box stands on
    node: str                # graph node from which the slot is approached
    unit: int | None = None
    row: int | None = None

    def align_pose(self, standoff: float, tip: float) -> Pose:
        """Robot pose (turning centre) that puts the fork tip `standoff` mm in front of the face."""
        r = math.radians(self.approach_heading)
        back = standoff + tip
        return Pose(self.face_x - back * math.cos(r), self.face_y - back * math.sin(r),
                    self.approach_heading)


def unit_row(unit: int) -> int:
    return (unit - 1) // 3 + 1


def unit_index(unit: int) -> int:
    """0 = unit at the workbench end of its row."""
    return (unit - 1) % 3


def serving_aisle(field: dict, row: int, blocked) -> int:
    """The open aisle from which a row is served (GaR p.22: every row stays reachable)."""
    options = [a for a, ai in field["aisles"].items() if row in ai["serves"] and a not in blocked]
    if not options:
        raise ValueError(f"row {row} unreachable with blocked aisles {blocked}")
    return min(options, key=lambda a: abs(field["aisles"][a]["travel_x"] - field["rows"][row]["x"]))


def unit_slot(field: dict, unit: int, aisle: int) -> SlotTarget:
    row, j = unit_row(unit), unit_index(unit)
    heading = float(field["aisles"][aisle]["serves"][row])
    rx = field["rows"][row]["x"]
    off = field["box_face_offset"]
    face_x = rx - off if heading == 0.0 else rx + off
    support = field["objects"]["rack"]["levels_mm"][field["pick_level"] - 1]
    return SlotTarget(f"U{unit}", face_x, field["unit_y"][j], heading, support,
                      f"A{aisle}U{j}", unit, row)


def workbench_slot(field: dict, x: float, name: str, node: str) -> SlotTarget:
    wb = field["workbench"]
    return SlotTarget(name, x, wb["y_front"], 90.0, wb["top_mm"], node)


def in_rect(x: float, y: float, r) -> bool:
    return r[0] <= x <= r[2] and r[1] <= y <= r[3]
