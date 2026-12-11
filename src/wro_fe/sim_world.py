"""Random official field setups for the simulator and an automatic scorer that applies the
official Advanced scoring tables (GaR p.24, p.29) to the final simulated state."""
from __future__ import annotations

import math
import random

from .geometry import Pose, in_rect, unit_index, unit_row
from .hal.sim_io import SimBox, SimWorld


def _unit_box(field: dict, u: int, product=None) -> SimBox:
    level = field["objects"]["rack"]["levels_mm"][field["pick_level"] - 1]
    return SimBox(field["rows"][unit_row(u)]["x"], field["unit_y"][unit_index(u)], level, 0.0,
                  product, home=f"U{u}")


def random_world(field: dict, mission: int, seed: int) -> SimWorld:
    rng = random.Random(1000 + seed)
    w = SimWorld(field, mission=mission)
    w.station = rng.choice(["A", "C"])
    w.blocked = tuple(rng.choice(field["blocked_configs"]))
    for a in w.blocked:
        x = field["aisles"][a]["travel_x"]
        w.cones += [(x, y) for y in field["cone_squares_y"]]
    if mission == 1:
        for u in range(1, 10):
            w.boxes[f"U{u}"] = _unit_box(field, u)
        drawn = rng.sample(range(1, 10), 5)
        w.cards = {a: u for a, u in zip(range(1, 6), drawn)}
    else:
        for row in (1, 2, 3):
            u = 3 * (row - 1) + rng.randint(1, 3)
            w.boxes[f"U{u}"] = _unit_box(field, u)
        pool = ["block", "block", "cylinder", "cylinder", "pyramid", "pyramid"]
        rng.shuffle(pool)
        wb = field["workbench"]
        for i, x in enumerate(field["workbench_product_x"]):
            w.boxes[f"WB{i}"] = SimBox(x, wb["y_front"] + 60, wb["top_mm"], 90.0, pool[i], home=f"WB{i}")
    return w


def start_pose(field: dict, world: SimWorld) -> Pose:
    return Pose(*field["stations"][world.station]["start"])


# ---------------------------------------------------------------------------- scoring
def _box_rect(b) -> tuple:
    """Axis-aligned footprint of a box (100 along its axis, 80 across)."""
    horiz = abs(math.cos(math.radians(b.axis_deg))) > 0.7
    hx, hy = (50, 40) if horiz else (40, 50)
    return (b.x - hx, b.y - hy, b.x + hx, b.y + hy)


def _inside(r, z) -> bool:
    return z[0] <= r[0] and z[1] <= r[1] and r[2] <= z[2] and r[3] <= z[3]


def _overlap(r, z) -> bool:
    return r[0] < z[2] and z[0] < r[2] and r[1] < z[3] and z[1] < r[3]


def score(field: dict, world: SimWorld, sim, left_start: bool) -> dict:
    """Official points (without the Surprise Rule) for the final simulated state."""
    wb = field["workbench"]
    wb_rect = (wb["x"] - wb["length"] / 2, wb["y_front"], wb["x"] + wb["length"] / 2, field["mat"]["y_size"])
    wbz = tuple(field["zones"]["workbench"])
    storage = (0, 0, field["mat"]["x_size"], field["zones"]["storage_y_max"])
    pts: dict[str, int] = {"leave_start": 1 if left_start else 0}
    boxes = world.boxes
    parked = False
    if sim is not None:
        pad = field["stations"]["A"]["pad"], field["stations"]["C"]["pad"]
        fp = sim.footprint()
        xs, ys = [p[0] for p in fp], [p[1] for p in fp]
        rr = (min(xs), min(ys), max(xs), max(ys))
        parked = any(_overlap(rr, tuple(p)) for p in pad) and not sim.carrying
    if world.mission == 1:
        req = {f"U{u}" for u in world.cards.values()}
        removed = [k for k in req if boxes[k].moved]
        pts["requested_removed"] = 3 * len(removed)
        if removed:
            pts["unrequested_stays"] = sum(1 for k, b in boxes.items() if k not in req and not b.moved)
        rb = [boxes[k] for k in req if not boxes[k].on_fork]
        pts["one_in_wb_zone"] = 10 if any(_inside(_box_rect(b), wbz) for b in rb if b.moved) else 0
        pts["one_outside_storage"] = 10 if any(not _overlap(_box_rect(b), storage) for b in rb if b.moved) else 0
        full = part = floor = 0
        for b in rb:
            if not b.upright or not b.moved:
                continue
            if abs(b.z - wb["top_mm"]) < 1 and _inside(_box_rect(b), wb_rect):
                full += 1
            elif abs(b.z - wb["top_mm"]) < 1:
                part += 1
            elif b.z == 0:
                floor += 1
        pts["on_workbench"] = 10 * full + 5 * part + 2 * floor
    else:
        level = field["objects"]["rack"]["levels_mm"][field["pick_level"] - 1]
        right = {"block": 1, "cylinder": 2, "pyramid": 3}
        full = part = upright = 0
        prod = [b for k, b in boxes.items() if k.startswith("WB") and not b.on_fork]
        for b in prod:
            if not b.upright:
                continue
            r = field["rows"][right[b.product]]
            d = field["objects"]["rack"]["depth"] / 2
            rack = (r["x"] - d, field["rack_y"][0], r["x"] + d, field["rack_y"][1])
            if abs(b.z - level) < 1 and _inside(_box_rect(b), rack):
                full += 1
            elif abs(b.z - level) < 1 and _overlap(_box_rect(b), rack):
                part += 1
            else:
                upright += 1
        pts["correct_row"] = 15 * full + 10 * part + 5 * upright
        if full + part:
            pts["empty_stays"] = 3 * sum(1 for k, b in boxes.items() if k.startswith("U") and not b.moved)
        moved = [b for b in prod if b.moved]
        pts["one_outside_wb_zone"] = 10 if any(not _overlap(_box_rect(b), wbz) for b in moved) else 0
        pts["one_in_storage"] = 10 if any(_inside(_box_rect(b), storage) for b in moved) else 0
    if sum(pts.values()) > 0 and parked:
        pts["parked"] = 10
    if sim is not None and sim.run_over:
        pts["note_run_over"] = 0
    pts["total"] = sum(v for k, v in pts.items() if k != "total")
    return pts
