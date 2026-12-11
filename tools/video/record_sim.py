"""Run one simulated mission and record everything needed to animate it.

    PYTHONPATH=src python3 tools/video/record_sim.py 1 15 out/m1.json

Records, every 0.04 s of simulated time: the robot's true pose, lift height, which box it
carries, and every box's position/height. Also records the mission log events (station found,
cards read, blocked aisles, pick, place, park...) with their times, the world setup (station,
cones, cards, products) and the final official score.
"""
from __future__ import annotations

import json
import logging
import pathlib
import sys

from wro_fe import main as wro_main
from wro_fe.hal import sim_io

DT = 0.04


def record(mission: int, seed: int, out: pathlib.Path) -> dict:
    frames: list[dict] = []
    events: list[dict] = []
    holder: dict = {}
    orig_step = sim_io.SimIO._step
    orig_init = sim_io.SimIO.__init__

    def init(self, *a, **k):
        orig_init(self, *a, **k)
        holder["io"] = self
        self._next_rec = 0.0

    def step(self, h):
        orig_step(self, h)
        if self.t >= self._next_rec and self.world is not None:
            self._next_rec += DT
            frames.append({
                "t": round(self.t, 3),
                "x": round(self.true.x, 1), "y": round(self.true.y, 1), "th": round(self.true.th, 2),
                "lift": round(self.tine_height(), 1),
                "carry": self.carrying,
                "boxes": {k: [round(b.x, 1), round(b.y, 1), round(b.z, 1), round(b.axis_deg, 1)]
                          for k, b in self.world.boxes.items()},
                "nev": len(self.events),
            })

    class Grab(logging.Handler):
        def emit(self, rec):
            # logged as log.info("%s", record_dict); logging stores a lone dict argument as rec.args
            if rec.name == "mission" and isinstance(rec.args, dict):
                events.append(dict(rec.args))

    sim_io.SimIO.__init__ = init
    sim_io.SimIO._step = step
    grab = Grab()
    mlog = logging.getLogger("mission")      # main() only resets the root handlers, not this one
    mlog.addHandler(grab)
    try:
        wro_main.main(["--sim", "--mission", str(mission), "--seed", str(seed), "--no-wait"])
    finally:
        mlog.removeHandler(grab)
        sim_io.SimIO.__init__ = orig_init
        sim_io.SimIO._step = orig_step
    io = holder["io"]
    w = io.world
    summary = dict(wro_main.LAST_SUMMARY)
    data = {
        "mission": mission, "seed": seed, "dt": DT,
        "station": w.station, "blocked": list(w.blocked), "cones": w.cones,
        "cards": {str(k): v for k, v in w.cards.items()},
        "products": {k: b.product for k, b in w.boxes.items() if b.product},
        "frames": frames, "sim_events": io.events, "events": events,
        "score": summary.get("score"), "summary": {k: v for k, v in summary.items() if k != "truth"},
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(data, default=str))
    return data


if __name__ == "__main__":
    m, s, o = int(sys.argv[1]), int(sys.argv[2]), pathlib.Path(sys.argv[3])
    d = record(m, s, o)
    print(f"mission {m} seed {s}: {len(d['frames'])} frames, score {d['score']['total']}")
