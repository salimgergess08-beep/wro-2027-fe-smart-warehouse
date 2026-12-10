"""Small 2-D geometry helpers + conversion of field objects (rack slots, workbench) to robot poses."""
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
    th: float = 0.0          # heading in degrees, 0 = +x

    def dist(self, o: "Pose") -> float:
        return math.hypot(o.x - self.x, o.y - self.y)

    def bearing_to(self, o: "Pose") -> float:
        return math.degrees(math.atan2(o.y - self.y, o.x - self.x))

    def to_local(self, x: float, y: float) -> tuple[float, float]:
        """World point -> robot frame (x forward, y left)."""
        c, s = math.cos(math.radians(self.th)), math.sin(math.radians(self.th))
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy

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
    aisle: str | None        # aisle prefix (e.g. "A1") or a node name for the workbench

    def align_pose(self, standoff: float, fork_tip_from_axle: float) -> Pose:
        """Rear-axle pose that puts the fork tip `standoff` mm in front of the face."""
        r = math.radians(self.approach_heading)
        back = standoff + fork_tip_from_axle
        return Pose(self.face_x - back * math.cos(r), self.face_y - back * math.sin(r),
                    self.approach_heading)


def rack_slot(field: dict, rack: str, face: str, slot: int, level: int) -> SlotTarget:
    """Rack slot -> SlotTarget.  slot 0..5 counts along the rack from its south end (150 mm pitch).
    level 1..3 = shelf levels (VERIFIED heights 135/225/315 mm from the official STL files)."""
    r = field["racks"][rack]
    obj = field["objects"]["rack"]
    if r.get("axis_deg", 90) != 90:
        raise NotImplementedError("only racks with their long axis along +y are modelled")
    half_len = obj["length"] / 2
    y = r["y"] - half_len + 15 + obj["slot_pitch"] * (slot + 0.5)
    if face == "W":
        x, heading = r["x"] - obj["depth"] / 2, 0.0
    elif face == "E":
        x, heading = r["x"] + obj["depth"] / 2, 180.0
    else:
        raise ValueError(face)
    aisle = field["rack_faces"][rack][face]
    return SlotTarget(f"{rack}{face}{slot}L{level}", x, y, heading,
                      obj["levels_mm"][level - 1], aisle)


def workbench_slot(field: dict, slot: int) -> SlotTarget:
    wb = field["workbench"]
    obj = field["objects"]["workbench"]
    pitch = obj["length"] / wb["slots"]
    x = wb["x"] - obj["length"] / 2 + pitch * (slot + 0.5)
    south = wb.get("face", "N") == "S"
    y = wb["y"] - obj["depth"] / 2 if south else wb["y"] + obj["depth"] / 2
    heading = 90.0 if south else 270.0
    return SlotTarget(f"WB{slot}", x, y, heading, obj["top_mm"], "WB")
