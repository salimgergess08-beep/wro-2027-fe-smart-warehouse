"""Entry point.

  Real robot (started by systemd at boot):   python3 -m wro_fe.main
  Simulator on any PC:                        python3 -m wro_fe.main --sim
"""
from __future__ import annotations

import argparse
import datetime
import logging
import pathlib
import sys
import time

from .config import Config
from .control.motion import Motion
from .geometry import Pose, rack_slot
from .missions.context import MissionContext
from .missions.runner import run_sequence
from .planning.graph import FieldGraph


def build_sim(cfg: Config, noise: bool = True, seed: int = 1):
    from .hal.sim_io import SimBox, SimIO, SimWorld
    from .perception import SimPerception

    start = Pose(*cfg.field["nodes"]["START"])
    world = SimWorld()
    # put a box on every slot named in the fallback tasks (so a sim run has something to pick)
    for i, t in enumerate(cfg.sequence.get("fallback_tasks", [])):
        s = rack_slot(cfg.field, t["rack"], t["face"], t["slot"], t["level"])
        import math
        r = math.radians(s.approach_heading)
        world.boxes[f"B{i}"] = SimBox(s.name, s.face_x + 50 * math.cos(r), s.face_y + 50 * math.sin(r),
                                      s.support_mm)
    f = cfg.field
    rk = f["objects"]["rack"]
    for r in f["racks"].values():
        world.obstacles.append((r["x"] - rk["depth"] / 2, r["y"] - rk["length"] / 2,
                                r["x"] + rk["depth"] / 2, r["y"] + rk["length"] / 2))
    wb, wo = f["workbench"], f["objects"]["workbench"]
    world.obstacles.append((wb["x"] - wo["length"] / 2, wb["y"] - wo["depth"] / 2,
                            wb["x"] + wo["length"] / 2, wb["y"] + wo["depth"] / 2))
    io = SimIO(cfg.robot, start, world, noise=noise, seed=seed)
    return io, SimPerception(io, cfg), start


LAST_SUMMARY: dict = {}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="run in the kinematic simulator")
    ap.add_argument("--config", default=None, help="config directory")
    ap.add_argument("--no-wait", action="store_true", help="do not wait for the start button")
    ap.add_argument("--seed", type=int, default=1, help="simulator noise seed")
    args = ap.parse_args(argv)

    cfg = Config.load(args.config)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    base = pathlib.Path(cfg.robot["logging"]["dir"]) if not args.sim else pathlib.Path("runs")
    run_dir = base / stamp
    try:
        run_dir.mkdir(parents=True, exist_ok=True)
    except OSError:
        run_dir = pathlib.Path("runs") / stamp
        run_dir.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s",
                        handlers=[logging.StreamHandler(sys.stdout),
                                  logging.FileHandler(run_dir / "run.log")])
    log = logging.getLogger("main")

    if args.sim:
        io, perception, start = build_sim(cfg, seed=args.seed)
    else:
        from .hal.pi_io import PiIO
        from .perception import RealPerception

        io = PiIO(cfg.robot)
        perception = RealPerception(io, cfg, run_dir)
        start = Pose(*cfg.field["nodes"]["START"])

    try:
        v = io.battery_v()
        if v is not None and v < cfg.robot["safety"]["min_battery_v"]:
            log.error("battery low: %.2f V", v)
            io.beep(5)
        # ---- wait for the start button (rules: power switch first, then start button)
        if not args.no_wait:
            log.info("READY - press the start button")
            io.beep(2)
            blink = False
            while not io.start_pressed():
                blink = not blink
                io.led(blink)
                io.drive(0, 0)          # keeps the Pico watchdog fed while waiting
                io.sleep(0.1)
            io.led(True)
        motion = Motion(io, cfg.robot, start)
        ctx = MissionContext(io, cfg, motion, perception, FieldGraph(cfg.field), run_dir)
        summary = run_sequence(ctx)
        LAST_SUMMARY.clear()
        LAST_SUMMARY.update(summary)
        if args.sim:
            summary["collisions"] = getattr(io, "collisions", 0)
        log.info("RUN SUMMARY %s", summary)
        if args.sim:
            log.info("sim events: %s", getattr(io, "events", []))
            log.info("sim collisions: %d", getattr(io, "collisions", 0))
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        io.stop()
        time.sleep(0.05) if not args.sim else None
        io.close()


if __name__ == "__main__":
    raise SystemExit(main())
