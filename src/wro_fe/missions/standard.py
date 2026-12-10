"""Mission implementations. Each mission is a function(ctx, **params) registered in MISSIONS.

Mapping to the (unconfirmed) 2027 tasks – see docs/01_rules_summary.md §5:
  home_lift    – start-up: home the fork (no points; required for every lift move)
  read_cards   – H2: read the dot card(s) and build the task list
  serve_tasks  – H1: pick each box from its rack slot and deliver it (workbench or another slot)
  identify_item– H3: classify the item in front of the camera (cube / cylinder / pyramid)
  park         – H5: drive to the parking area and stop
Cone avoidance (H4) is built into every drive (primitives.navigate re-plans around cones).
"""
from __future__ import annotations

from ..control.motion import Abort
from ..geometry import rack_slot, workbench_slot
from ..vision import dot_cards
from . import primitives as P
from .context import MissionContext


def home_lift(ctx: MissionContext) -> None:
    ctx.io.lift_home()
    t_end = ctx.io.now() + 8.0
    while not ctx.motion.tel.lift_homed:
        if ctx.io.now() > t_end:
            raise Abort("lift homing failed – check the limit switch")
        ctx.motion.tick(0, 0)
    ctx.event("lift_homed")


def read_cards(ctx: MissionContext, at: str | None = None) -> None:
    key, agreement = ctx.perception.read_card_key()
    task = dot_cards.lookup(key, ctx.cfg.dot_cards)
    ctx.event("card", key=key, agreement=agreement, task=task)
    if task is None:
        ctx.tasks = list(ctx.cfg.sequence.get("fallback_tasks", []))
        ctx.event("card_fallback", n=len(ctx.tasks))
    else:
        # a card may encode one task (dict) or several (list)
        ctx.tasks = task if isinstance(task, list) else [task]


def _source_slot(ctx, t):
    return rack_slot(ctx.cfg.field, t["rack"], t["face"], t["slot"], t["level"])


def _dest_slot(ctx, t):
    d = t.get("deliver", "WB")
    if d == "WB":
        s = workbench_slot(ctx.cfg.field, ctx.wb_next_slot % ctx.cfg.field["workbench"]["slots"])
        return s
    return rack_slot(ctx.cfg.field, d["rack"], d["face"], d["slot"], d["level"])


def serve_tasks(ctx: MissionContext) -> None:
    reserve = ctx.cfg.robot["safety"]["park_reserve_s"]
    pending = list(ctx.tasks)
    while pending:
        # greedy: nearest source slot first
        pose = ctx.motion.pose
        pending.sort(key=lambda t: pose.dist(_source_slot(ctx, t).align_pose(0, 0)))
        t = pending.pop(0)
        src, dst = _source_slot(ctx, t), _dest_slot(ctx, t)
        if not (P.reachable(ctx, src) and P.reachable(ctx, dst)):
            ctx.event("task_skipped", task=t, reason="height out of lift range")
            continue
        if ctx.time_left() < reserve + 25:
            ctx.event("task_skipped", task=t, reason="time")
            break
        try:
            ok_pick = P.pick(ctx, src)
            if not ok_pick:
                ctx.event("pick_retry", slot=src.name)
                ok_pick = P.pick(ctx, src)
            if not ok_pick:
                ctx.done.append({"task": t, "ok": False})
                continue
            ok = P.place(ctx, dst)
            if dst.aisle == "WB":
                ctx.wb_next_slot += 1
            ctx.done.append({"task": t, "ok": ok})
        except Abort as e:
            ctx.event("task_abort", task=t, error=str(e))
            ctx.done.append({"task": t, "ok": False, "error": str(e)})
            if "run time" in str(e):
                raise


def identify_item(ctx: MissionContext) -> None:
    votes = [ctx.perception.item_shape() for _ in range(5)]
    votes = [v for v in votes if v]
    shape = max(set(votes), key=votes.count) if votes else None
    ctx.event("item", shape=shape)


def park(ctx: MissionContext, at: str = "PARK") -> None:
    P.navigate(ctx, at)
    node = ctx.graph.nodes[at]
    ctx.motion.k_turn(node.th, tol_deg=10)
    ctx.motion.halt()
    ctx.event("parked", pose=P._p(ctx.motion.pose))


MISSIONS = {
    "home_lift": home_lift,
    "read_cards": read_cards,
    "serve_tasks": serve_tasks,
    "identify_item": identify_item,
    "park": park,
}
