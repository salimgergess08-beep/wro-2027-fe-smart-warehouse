"""Run the mission sequence from config/mission_sequence.yaml with a global time limit."""
from __future__ import annotations

import logging

from ..control.motion import Abort
from .context import MissionContext
from .standard import MISSIONS, park

log = logging.getLogger("runner")


def run_sequence(ctx: MissionContext) -> dict:
    ctx.t_start = ctx.io.now()
    lim = ctx.cfg.robot["safety"]["run_time_limit_s"]
    ctx.motion.deadline = ctx.t_start + lim
    parked = False
    for step in ctx.cfg.sequence["sequence"]:
        step = dict(step)
        name = step.pop("mission")
        ctx.event("mission_start", mission=name)
        try:
            MISSIONS[name](ctx, **step)
            parked = parked or name == "park"
            ctx.event("mission_end", mission=name, ok=True)
        except Abort as e:
            ctx.event("mission_end", mission=name, ok=False, error=str(e))
            if "run time" in str(e):
                break
    if not parked and ctx.time_left() > 5:
        try:
            ctx.motion.deadline = ctx.t_start + lim + 30
            park(ctx)
        except Abort as e:
            ctx.event("park_failed", error=str(e))
    ctx.io.stop()
    summary = {"served": sum(1 for d in ctx.done if d.get("ok")), "attempted": len(ctx.done),
               "time_s": round(ctx.io.now() - ctx.t_start, 1)}
    ctx.event("summary", **summary)
    return summary
