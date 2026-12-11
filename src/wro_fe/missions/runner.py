"""Run one mission with the global time limit (GR p.18: 3 minutes)."""
from __future__ import annotations

import logging

from ..control.motion import Abort
from .context import MissionContext
from .standard import MISSIONS
from . import primitives as P

log = logging.getLogger("runner")


def run_mission(ctx: MissionContext, mission: int) -> dict:
    ctx.t_start = ctx.io.now()
    lim = ctx.cfg.robot["safety"]["run_time_limit_s"]
    ctx.motion.deadline = ctx.t_start + lim - 1.0
    ctx.event("mission_start", mission=mission)
    try:
        MISSIONS[mission](ctx)
        ctx.event("mission_end", ok=True)
    except Abort as e:
        ctx.event("mission_end", ok=False, error=str(e))
        if "run ended" not in str(e) and ctx.time_left() > 8:
            try:                      # always try to park: 10 points
                P.park(ctx)
            except Abort as e2:
                ctx.event("park_failed", error=str(e2))
    ctx.io.stop()
    summary = {"mission": mission, "trips_ok": sum(1 for d in ctx.done if d.get("ok")),
               "trips": len(ctx.done), "time_s": round(ctx.io.now() - ctx.t_start, 1),
               "station": ctx.station, "blocked": list(ctx.blocked)}
    ctx.event("summary", **summary)
    return summary
