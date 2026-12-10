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
    tasks: list = field(default_factory=list)       # from dot cards (or fallback)
    done: list = field(default_factory=list)        # results of served tasks
    wb_next_slot: int = 0
    t_start: float = 0.0

    def event(self, kind: str, **data) -> None:
        """Log a structured event (also to <run_dir>/events.jsonl for after-run analysis)."""
        rec = {"t": round(self.io.now() - self.t_start, 2), "event": kind, **data}
        log.info("%s", rec)
        if self.run_dir:
            with open(self.run_dir / "events.jsonl", "a") as f:
                f.write(json.dumps(rec) + "\n")

    def time_left(self) -> float:
        lim = self.cfg.robot["safety"]["run_time_limit_s"]
        return lim - (self.io.now() - self.t_start)
