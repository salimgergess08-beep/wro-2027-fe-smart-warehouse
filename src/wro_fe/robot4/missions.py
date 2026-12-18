"""Robot 4 "Belt + Claw": the two Advanced missions (GaR p.21-29).

Mission 1  Route Replanning: read the 5 order cards, find the 2 blocked aisles (aisle 2 with 4, or
           aisle 3 with 1, GaR p.22), plan 2 trips (3 boxes + 2 boxes), pick each box from its
           rack with the claw, stack them on the belt, roll them off onto the bench, park.
Mission 2  Product Classification: classify the 4 products on the bench, find the blocked aisles,
           pick 3 + 1 boxes from the bench with the claw, put each on a free middle-level unit of
           its row (block 1-3, cylinder 4-6, pyramid 7-9) with the claw, park.
"""
from __future__ import annotations

import math

from ..control.motion import Abort
from ..geometry import Pose, serving_aisle, unit_row, unit_slot
from ..missions import primitives as P
from ..missions.standard import ROW_OF_PRODUCT, detect_blocked
from . import actions as A
from .actions import R4Context
from .planner import plan_mission1, plan_mission2

CARD_LOOK_BACK = 120     # reverse this far from the reading pose: the 35 deg camera then sees whole cards
PRODUCT_LOOK_BACK = 60   # same for the 4 products (all 4 inside the 66 deg view)


# ---------------------------------------------------------------------------- common
def start_up(ctx: R4Context) -> None:
    A.home_all(ctx)
    A.jaws(ctx, close=True)
    A.detect_station(ctx)
    A.claw_to(ctx, A.carry_height(ctx))


def graph_cost(ctx: R4Context):
    memo: dict = {}

    def cost(a: str, b: str) -> float:
        if (a, b) not in memo:
            path = ctx.graph.path(a, b)
            memo[(a, b)] = math.inf if path is None else ctx.graph.path_length(path) + 120.0 * (len(path) - 1)
        return memo[(a, b)]
    return cost


def read_orders(ctx: R4Context, group: str) -> None:
    """Read the order cards of one side ('A' = areas 1-3, 'C' = areas 4-6). A duplicate or missing
    card means a misread (5 cards drawn without replacement, area 6 empty): read again."""
    f = ctx.cfg.field
    areas = [1, 2, 3] if group == "A" else [4, 5, 6]
    x, y, th = f["poses"]["read_" + group]
    P.navigate(ctx, ctx.graph.nearest(Pose(x, y)))
    ctx.motion.turn_to(th)
    ctx.motion.drive_distance(CARD_LOOK_BACK, -150)
    got = ctx.perception.read_cards(ctx.motion.pose, areas)
    for attempt in range(2):
        others = [u for a, u in ctx.orders.items() if a not in areas and u is not None]
        vals = [u for a, u in got.items() if a <= 5 and u is not None]
        doubtful = [a for a in areas if a <= 5 and (got.get(a) is None or vals.count(got[a]) > 1 or got[a] in others)]
        if not doubtful:
            break
        ctx.event("cards_recheck", group=group, doubtful=doubtful, read=got)
        if attempt == 0:
            ctx.motion.drive_distance(40, -100)
        again = ctx.perception.read_cards(ctx.motion.pose, areas)
        for a in doubtful:
            if again.get(a) is not None:
                got[a] = again[a]
    for a, u in got.items():
        if u is not None:
            ctx.orders[a] = u
    ctx.event("cards", group=group, read=got)


def _trip_time(ctx: R4Context) -> float:
    durs = [d["dur"] for d in ctx.done if "dur" in d]
    est = ctx.r["safety"]["trip_estimate_s"]
    return max(est * 0.6, sum(durs) / len(durs)) if durs else est


def _park_time(ctx: R4Context) -> float:
    p = ctx.motion.pose
    return min(p.dist(ctx.graph.nodes[n]) for n in ("STA", "STC")) / 300.0 + 6.0


def _time_for(ctx: R4Context, seconds: float) -> bool:
    ok = ctx.time_left() > seconds + _park_time(ctx) + 3.0
    if not ok:
        ctx.event("time_check", left=round(ctx.time_left(), 1), need=round(seconds, 1))
    return ok


def finish(ctx: R4Context) -> None:
    lim = ctx.r["safety"]["run_time_limit_s"]
    ctx.motion.deadline = ctx.t_start + lim - 1.0
    try:
        A.claw_to(ctx, A.carry_height(ctx))
        P.park(ctx)
    except Abort as e:
        ctx.event("park_failed", error=str(e))


def _fatal(e: Abort) -> bool:
    s = str(e)
    return "run time" in s or "run ended" in s or "emergency" in s


# ---------------------------------------------------------------------------- Mission 1
def route_replanning(ctx: R4Context) -> None:
    f = ctx.cfg.field
    start_up(ctx)
    near, far = ("A", "C") if ctx.station == "A" else ("C", "A")
    read_orders(ctx, near)
    detect_blocked(ctx)
    read_orders(ctx, far)
    units = sorted({u for a, u in ctx.orders.items() if a <= 5 and u is not None})
    ctx.event("order_list", units=units)

    def slot(u):
        return unit_slot(f, u, serving_aisle(f, unit_row(u), ctx.blocked))

    cost = graph_cost(ctx)
    here = ctx.graph.nearest(ctx.motion.pose)
    trips, c = plan_mission1(units, lambda u: slot(u).node, here, "L1143", cost)
    ctx.event("plan", trips=trips, cost=round(c))
    places = list(range(len(f["workbench_place_x"])))
    for trip in trips:
        t0 = ctx.io.now()
        if not _time_for(ctx, 9.0 * len(trip) + 12.0):
            ctx.event("trip_skipped", units=trip, reason="time")
            break
        picked = []
        for u in trip:
            if picked and not _time_for(ctx, 9.0 * (len(picked) + 1) + 12.0):
                ctx.event("pick_skipped", unit=u, reason="time")
                break
            try:
                ok = A.pick_rack(ctx, slot(u), u) or A.pick_rack(ctx, slot(u), u)
                if ok:
                    A.stow(ctx, u)
                    picked.append(u)
                else:
                    ctx.done.append({"unit": u, "ok": False})
            except Abort as e:
                ctx.event("pick_abort", unit=u, error=str(e))
                if _fatal(e):
                    raise
        # unload every box we carry, nearest free bench place first
        while ctx.n_cargo() and places:
            i = min(places, key=lambda k: abs(f["workbench_place_x"][k] - ctx.motion.pose.x))
            try:
                lab = A.unload_bench(ctx, f"W{i}")
                places.remove(i)
                ctx.done.append({"unit": lab, "ok": True, "wb": i, "dur": ctx.io.now() - t0})
                t0 = ctx.io.now()
            except Abort as e:
                ctx.event("unload_abort", place=i, error=str(e))
                if _fatal(e):
                    raise
                places.remove(i)
    finish(ctx)


# ---------------------------------------------------------------------------- Mission 2
def _row_units(row: int) -> list[int]:
    return [3 * (row - 1) + k for k in (1, 2, 3)]


def classify(ctx: R4Context) -> list:
    f = ctx.cfg.field
    P.navigate(ctx, "L1143")
    ctx.motion.turn_to(90)
    ctx.motion.drive_distance(PRODUCT_LOOK_BACK, -120)
    box_xy = [(x, f["workbench"]["y_front"] + 60) for x in f["workbench_product_x"]]
    shapes = ctx.perception.products(ctx.motion.pose, box_xy)
    for _ in range(2):      # 2 of each product exist (GaR p.25): 3 of a kind = a misread
        over = [k for k in ROW_OF_PRODUCT if shapes.count(k) > 2]
        missing = [i for i, k in enumerate(shapes) if k is None]
        if not over and not missing:
            break
        again = ctx.perception.products(ctx.motion.pose, box_xy)
        ctx.event("products_recheck", first=shapes, second=again)
        shapes = [again[i] if (shapes[i] in over or shapes[i] is None) and again[i] else shapes[i]
                  for i in range(len(shapes))]
    ctx.event("products", shapes=shapes)
    return shapes


def product_classification(ctx: R4Context) -> None:
    f = ctx.cfg.field
    start_up(ctx)
    shapes = classify(ctx)
    detect_blocked(ctx)
    filled: set[int] = set()

    def row_of(i):
        k = shapes[i]
        if k in ROW_OF_PRODUCT:
            return ROW_OF_PRODUCT[k]
        # unknown product: the row with the most free units still scores "upright" points
        return max((1, 2, 3), key=lambda r: sum(1 for u in _row_units(r) if u not in filled | ctx.occupied))

    def row_node(row):
        u = _row_units(row)[0]
        return unit_slot(f, u, serving_aisle(f, row, ctx.blocked)).node

    cost = graph_cost(ctx)
    boxes = {i: row_node(row_of(i)) for i in range(len(f["workbench_product_x"]))}
    trips, c = plan_mission2(boxes, lambda i: f"P{i}", ctx.graph.nearest(ctx.motion.pose), cost)
    ctx.event("plan", trips=trips, rows={i: row_of(i) for i in boxes}, cost=round(c))
    box_y = f["workbench"]["y_front"] + 60
    for trip in trips:
        t0 = ctx.io.now()
        if not _time_for(ctx, 12.0 * len(trip) + 8.0):
            ctx.event("trip_skipped", boxes=trip, reason="time")
            break
        loaded = []
        for i in trip:
            try:
                if A.pick_bench(ctx, f"P{i}", box_y, i):
                    A.stow(ctx, i)
                    loaded.append(i)
                else:
                    ctx.done.append({"box": i, "ok": False})
            except Abort as e:
                ctx.event("pick_abort", box=i, error=str(e))
                if _fatal(e):
                    raise
        for i in reversed(loaded):                 # last in, first out
            row = row_of(i)
            placed = False
            candidates = _row_units(row) + [u for r in (1, 2, 3) if r != row for u in _row_units(r)]
            try:
                for u in candidates:
                    if u in filled or u in ctx.occupied:
                        continue
                    if not _time_for(ctx, 8.0):
                        break
                    dst = unit_slot(f, u, serving_aisle(f, unit_row(u), ctx.blocked))
                    P.navigate(ctx, dst.node)
                    A.settle_in_aisle(ctx, dst)
                    ctx.motion.turn_to(dst.approach_heading, tol_deg=1.0)
                    if A.unit_occupied(ctx, dst):
                        ctx.occupied.add(u)
                        ctx.event("unit_occupied", unit=u)
                        continue
                    placed = A.place_rack(ctx, dst, i)
                    filled.add(u)
                    ctx.done.append({"box": i, "ok": placed, "unit": u, "dur": ctx.io.now() - t0})
                    t0 = ctx.io.now()
                    break
            except Abort as e:
                ctx.event("place_abort", box=i, error=str(e))
                if _fatal(e):
                    raise
            if not placed:
                ctx.event("not_placed", box=i, row=row)
    finish(ctx)


MISSIONS = {1: route_replanning, 2: product_classification}
