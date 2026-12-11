"""Everything a mission needs, bundled in one object."""
from __future__ import annotations

import json
import logging
import pathlib
from dataclasses import dataclass, field

from ..config import Config
from ..control.motion import Motion
from ..perception import Perception
from ..planning.graph import FieldGraph

log = logging.getLogger("mission")


@dataclass
class MissionContext:
    io: object
    cfg: Config
    motion: Motion
    perception: Perception
    graph: FieldGraph
    run_dir: pathlib.Path | None = None
    station: str | None = None                       # "A" or "C" (detected at the start)
    blocked: tuple = ()                              # blocked aisle numbers (detected)
    orders: dict = field(default_factory=dict)       # order area -> rack unit (Mission 1)
    done: list = field(default_factory=list)         # results of trips
    occupied: set = field(default_factory=set)       # rack units seen/known to hold a box
    wb_used: set = field(default_factory=set)        # workbench places already filled
    carry_offset: float = 140.0                      # carried box centre, mm ahead of the turning centre
    t_start: float = 0.0

    def event(self, kind: str, **data) -> None:
        """Log a structured event (also to <run_dir>/events.jsonl for after-run analysis)."""
        rec = {"t": round(self.io.now() - self.t_start, 2), "event": kind, **data}
        log.info("%s", rec)
        if self.run_dir:
            with open(self.run_dir / "events.jsonl", "a") as f:
                f.write(json.dumps(rec, default=str) + "\n")

    def time_left(self) -> float:
        lim = self.cfg.robot["safety"]["run_time_limit_s"]
        return lim - (self.io.now() - self.t_start)
