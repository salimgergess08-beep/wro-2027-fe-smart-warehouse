"""The two Advanced missions of WRO 2027 FE "Smart Warehouse" (GaR p.21-29).

route_replanning        Mission 1: read the 5 dot cards, find the blocked aisles, bring the 5
                        requested boxes from the racks to the workbench, park.
product_classification  Mission 2: classify the products in the 4 workbench boxes, put each box on
                        a free middle level of the right row (block 1-3, cylinder 4-6, pyramid 7-9),
                        park.
Both start with: home the lift, detect the start station (side ToF), and end with parking.
"""
from __future__ import annotations

import math

from ..control.motion import Abort
from ..geometry import Pose, serving_aisle, unit_index, unit_row, unit_slot, workbench_slot
from . import primitives as P
from .context import MissionContext

ROW_OF_PRODUCT = {"block": 1, "cylinder": 2, "pyramid": 3}      # GaR p.25


# ---------------------------------------------------------------------------- common steps
def start_up(ctx: MissionContext) -> None:
    P.home_lift(ctx)
    P.detect_station(ctx)
    # leave the wall: 60 mm forward so the robot can turn on the spot (rear radius 172 mm)
    ctx.motion.drive_distance(60, 200)
    P.set_tine(ctx, ctx.cfg.robot["lift"]["travel_height"])


def detect_blocked(ctx: MissionContext) -> tuple:
    """Stand at the cone_look pose (facing the rack ends) and count cones in aisles 2 and 3.
    Only two layouts exist (GaR p.22): cones in aisle 2 -> {2, 4}; in aisle 3 -> {3, 1}."""
    f = ctx.cfg.field
    x, y, th = f["poses"]["cone_look"]
    P.navigate(ctx, ctx.graph.nearest(Pose(x, y)))
    ctx.motion.turn_to(th)
    counts = {2: 0, 3: 0}
    for attempt in range(2):
        for _ in range(3):
            for cx, cy in ctx.perception.cones_world(ctx.motion.pose):
                for a in counts:
                    if abs(cx - f["aisles"][a]["travel_x"]) < 150 and abs(cy - f["cone_squares_y"][0]) < 200:
                        counts[a] += 1
            ctx.motion.tick(0, 0)
        if counts[2] != counts[3]:
            break
        ctx.motion.drive_distance(150, 150)          # not decisive: look again from closer
    blocked = (2, 4) if counts[2] > counts[3] else (3, 1) if counts[3] > counts[2] else None
    if blocked is None:
        ctx.event("blocked_uncertain", counts=counts)
        blocked = tuple(f["blocked_configs"][0])
    ctx.blocked = blocked
    for a in blocked:
        ctx.graph.block_aisle(a)
    ctx.event("blocked", aisles=list(blocked), counts=counts)
    return blocked


def read_orders(ctx: MissionContext, group: str) -> None:
    """Read the order cards of one side: group 'A' = areas 1-3, 'C' = areas 4-6."""
    f = ctx.cfg.field
    areas = [1, 2, 3] if group == "A" else [4, 5, 6]
    x, y, th = f["poses"]["read_" + group]
    P.navigate(ctx, ctx.graph.nearest(Pose(x, y)))
    ctx.motion.turn_to(th)
    got = ctx.perception.read_cards(ctx.motion.pose, areas)
    # plausibility: the 5 cards are drawn WITHOUT replacement (GaR p.18), areas 1-5 hold one card
    # each and area 6 is empty -> a duplicate or a missing card means a misread: look again from
    # 80 mm closer (bigger dots) and keep the new reading for the doubtful areas
    for attempt in range(2):
        others = [u for a, u in ctx.orders.items() if a not in areas and u is not None]
        vals = [u for a, u in got.items() if a <= 5 and u is not None]
        doubtful = [a for a in areas if a <= 5 and (got.get(a) is None
                    or vals.count(got[a]) > 1 or got[a] in others)]
        if not doubtful:
            break
        ctx.event("cards_recheck", group=group, doubtful=doubtful, read=got)
        if attempt == 0:
            ctx.motion.drive_distance(80, 100)
        again = ctx.perception.read_cards(ctx.motion.pose, areas)
        for a in doubtful:
            if again.get(a) is not None:
                got[a] = again[a]
    for a, u in got.items():
        if u is not None:
            ctx.orders[a] = u
    ctx.event("cards", group=group, read=got)


def _trip_ok(ctx: MissionContext) -> bool:
    """Start another trip only if it AND the drive to the nearest charging station still fit.
    Trip time = mean of the trips done so far (prior: trip_estimate_s); parking time from the
    distance to the nearest station (any overlap with the pad scores 10 points)."""
    s = ctx.cfg.robot["safety"]
    durs = [d["dur"] for d in ctx.done if "dur" in d]
    trip = max(s["trip_estimate_s"], sum(durs) / len(durs)) if durs else s["trip_estimate_s"]
    p = ctx.motion.pose
    park_d = min(p.dist(ctx.graph.nodes[n]) for n in ("STA", "STC"))
    park = park_d / 350.0 + 5.0
    ok = ctx.time_left() > trip + park + 3.0
    if not ok:
        ctx.event("time_check", left=round(ctx.time_left(), 1), trip=round(trip, 1), park=round(park, 1))
    return ok


def finish(ctx: MissionContext) -> None:
    lim = ctx.cfg.robot["safety"]["run_time_limit_s"]
    ctx.motion.deadline = ctx.t_start + lim - 1.0
    try:
        P.park(ctx)
    except Abort as e:
        ctx.event("park_failed", error=str(e))


# ---------------------------------------------------------------------------- Mission 1
def route_replanning(ctx: MissionContext) -> None:
    f = ctx.cfg.field
    start_up(ctx)
    near, far = ("A", "C") if ctx.station == "A" else ("C", "A")
    read_orders(ctx, near)
    detect_blocked(ctx)
    read_orders(ctx, far)
    units = sorted({u for a, u in ctx.orders.items() if a <= 5 and u is not None})
    if ctx.orders.get(6) is not None:
        ctx.event("warning", msg="area 6 should be empty", read=ctx.orders.get(6))
    ctx.event("order_list", units=units)

    # group units by the aisle that serves them; nearest aisle first; workbench end first
    def aisle_of(u):
        return serving_aisle(f, unit_row(u), ctx.blocked)

    pose = ctx.motion.pose
    units.sort(key=lambda u: (abs(f["aisles"][aisle_of(u)]["travel_x"] - pose.x), unit_index(u)))
    order = [2, 1, 3, 0, 4]                         # workbench places, centre first
    for u in units:
        if not _trip_ok(ctx):
            ctx.event("trip_skipped", unit=u, reason="time")
            break
        src = unit_slot(f, u, aisle_of(u))
        t0 = ctx.io.now()
        try:
            ok = P.pick(ctx, src)
            if not ok:
                ctx.event("pick_retry", unit=u)
                ok = P.pick(ctx, src)
            if not ok:
                ctx.done.append({"unit": u, "ok": False})
                continue
            i = next(i for i in order if i not in ctx.wb_used)
            dst = workbench_slot(f, f["workbench_place_x"][i], f"WB{i}", f"W{i}")
            # carried box centre lands on the workbench centre line: face = y_front + 10
            dst.face_y += 10
            placed = P.place(ctx, dst)
            ctx.wb_used.add(i)
            ctx.done.append({"unit": u, "ok": placed, "wb": i, "dur": ctx.io.now() - t0})
        except Abort as e:
            ctx.event("trip_abort", unit=u, error=str(e))
            ctx.done.append({"unit": u, "ok": False, "error": str(e)})
            if "run time" in str(e) or "run ended" in str(e):
                raise
    finish(ctx)


# ---------------------------------------------------------------------------- Mission 2
def product_classification(ctx: MissionContext) -> None:
    f = ctx.cfg.field
    start_up(ctx)
    # 1. classify the 4 products from in front of the workbench (one pose sees all 4 boxes)
    P.navigate(ctx, "L1143")
    ctx.motion.turn_to(90)
    box_xy = [(x, f["workbench"]["y_front"] + 60) for x in f["workbench_product_x"]]
    shapes = ctx.perception.products(ctx.motion.pose, box_xy)
    # plausibility: 2 of each product exist (GaR p.25) -> a type seen 3+ times means a misread;
    # look again and take the second reading for those boxes
    for _ in range(2):
        over = [k for k in ROW_OF_PRODUCT if shapes.count(k) > 2]
        if not over:
            break
        again = ctx.perception.products(ctx.motion.pose, box_xy)
        ctx.event("products_recheck", first=shapes, second=again)
        shapes = [again[i] if shapes[i] in over and again[i] else shapes[i] for i in range(len(shapes))]
    ctx.event("products", shapes=shapes)
    # 2. blocked aisles
    detect_blocked(ctx)
    # 3. plan: each box -> its row; units filled from the workbench end; occupancy checked on site
    filled: set[int] = set()
    plan = []
    for i, k in enumerate(shapes):
        row = ROW_OF_PRODUCT.get(k)
        plan.append((i, row))
    # do known-class boxes first, ordered so we work aisle by aisle from the robot's side
    pose = ctx.motion.pose

    def row_cost(row):
        if row is None:
            return 1e9
        return abs(f["aisles"][serving_aisle(f, row, ctx.blocked)]["travel_x"] - pose.x)

    plan.sort(key=lambda t: row_cost(t[1]))
    for i, row in plan:
        if not _trip_ok(ctx):
            ctx.event("trip_skipped", box=i, reason="time")
            break
        if row is None:            # unknown product: the row with the most free units (5 upright pts)
            row = max((1, 2, 3), key=lambda r: sum(1 for u in _row_units(r) if u not in filled | ctx.occupied))
        src = workbench_slot(f, f["workbench_product_x"][i], f"P{i}", f"P{i}")
        src.face_y += 10                             # boxes stand 10 mm behind the front edge
        t0 = ctx.io.now()
        try:
            # second, close-up look from straight in front of this box; a disagreement is
            # settled by a third look (majority of three)
            P.navigate(ctx, src.node)
            ctx.motion.turn_to(90)
            k2 = ctx.perception.products(ctx.motion.pose, [box_xy[i]])[0]
            if k2 is not None and k2 != shapes[i]:
                k3 = ctx.perception.products(ctx.motion.pose, [box_xy[i]])[0]
                votes = [shapes[i], k2, k3]
                best = max(set(v for v in votes if v), key=votes.count)
                ctx.event("product_vote", box=i, votes=votes, result=best)
                if best != shapes[i]:
                    shapes[i] = best
                    row = ROW_OF_PRODUCT[best]
            if not (P.pick(ctx, src) or P.pick(ctx, src)):
                ctx.done.append({"box": i, "ok": False})
                continue
            placed = False
            # the right row first; if it has no free unit (a misread elsewhere), any free unit
            # still scores "upright" points instead of carrying the box to the end
            candidates = _row_units(row) + [u for r in (1, 2, 3) if r != row for u in _row_units(r)]
            for u in candidates:
                if u in filled or u in ctx.occupied:
                    continue
                dst = unit_slot(f, u, serving_aisle(f, (u - 1) // 3 + 1, ctx.blocked))
                P.navigate(ctx, dst.node)
                ctx.motion.turn_to(dst.approach_heading)
                # the camera looks over the carried box (box top 153 mm, sight line ~310 mm there)
                if P.unit_occupied(ctx, dst):
                    ctx.occupied.add(u)
                    ctx.event("unit_occupied", unit=u)
                    continue
                placed = P.place(ctx, dst)
                filled.add(u)
                ctx.done.append({"box": i, "ok": placed, "unit": u, "dur": ctx.io.now() - t0})
                break
            if not placed:
                ctx.event("no_free_unit", box=i, row=row)
        except Abort as e:
            ctx.event("trip_abort", box=i, error=str(e))
            ctx.done.append({"box": i, "ok": False, "error": str(e)})
            if "run time" in str(e) or "run ended" in str(e):
                raise
    finish(ctx)


def _row_units(row: int) -> list[int]:
    return [3 * (row - 1) + k for k in (1, 2, 3)]


MISSIONS = {
    1: route_replanning,
    2: product_classification,
}
