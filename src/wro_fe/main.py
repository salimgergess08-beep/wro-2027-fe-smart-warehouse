"""Entry point.

  Real robot (started by systemd at boot):   python3 -m wro_fe.main
  Simulator on any PC:                        python3 -m wro_fe.main --sim --mission 1 --seed 3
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
from .geometry import Pose
from .missions.context import MissionContext
from .missions.runner import run_mission
from .planning.graph import FieldGraph

LAST_SUMMARY: dict = {}


def build_sim(cfg: Config, mission: int, seed: int, noise: bool = True):
    from .hal.sim_io import SimIO
    from .perception import SimPerception
    from .sim_world import random_world, start_pose

    world = random_world(cfg.field, mission, seed)
    true_start = start_pose(cfg.field, world)
    io = SimIO(cfg.robot, true_start, world, noise=noise, seed=seed)
    return io, SimPerception(io, cfg), world


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="run in the kinematic simulator")
    ap.add_argument("--mission", type=int, default=None, help="1 = Route Replanning, 2 = Product Classification")
    ap.add_argument("--config", default=None, help="config directory")
    ap.add_argument("--no-wait", action="store_true", help="do not wait for the start button")
    ap.add_argument("--seed", type=int, default=1, help="simulator: field randomisation + noise seed")
    args = ap.parse_args(argv)

    cfg = Config.load(args.config)
    mission = args.mission or int(cfg.sequence.get("mission", 1))
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    base = pathlib.Path(cfg.robot["logging"]["dir"]) if not args.sim else pathlib.Path("runs")
    run_dir = base / stamp
    try:
        run_dir.mkdir(parents=True, exist_ok=True)
    except OSError:
        run_dir = pathlib.Path("runs") / stamp
        run_dir.mkdir(parents=True, exist_ok=True)
    root = logging.getLogger()
    for h in list(root.handlers):
        root.removeHandler(h)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s",
                        handlers=[logging.StreamHandler(sys.stdout),
                                  logging.FileHandler(run_dir / "run.log")])
    log = logging.getLogger("main")

    world = None
    if args.sim:
        io, perception, world = build_sim(cfg, mission, args.seed)
    else:
        from .hal.pi_io import PiIO
        from .perception import RealPerception

        io = PiIO(cfg.robot, cfg.pins or None)
        log.info("hardware: %s", io.health())
        perception = RealPerception(io, cfg, run_dir)
    # The robot does not know its station yet: start from A's pose; detect_station() corrects it.
    start = Pose(*cfg.field["stations"]["A"]["start"])

    try:
        v = io.battery_v()
        if v is not None and v < cfg.robot["safety"]["min_battery_v"]:
            log.error("battery low: %.2f V", v)
            io.beep(5)
        # ---- waiting state, then the single start button (GR 6.11-6.13)
        if not args.no_wait:
            log.info("READY (mission %d) - press the start button", mission)
            io.beep(2)
            blink = False
            while not io.start_pressed():
                blink = not blink
                io.led(blink)
                io.drive(0, 0)          # keeps the Pico watchdog fed while waiting
                io.sleep(0.1)
            io.led(True)
        motion = Motion(io, cfg.robot, start)
        graph = FieldGraph(cfg.field, tip=cfg.robot["geometry"]["tine_x1"])
        ctx = MissionContext(io, cfg, motion, perception, graph, run_dir)
        summary = run_mission(ctx, mission)
        if args.sim:
            from .sim_world import score

            summary["score"] = score(cfg.field, world, io, io.left_start)
            summary["collisions"] = io.collisions
            summary["run_over"] = io.run_over
            summary["truth"] = {"station": world.station, "blocked": list(world.blocked),
                                "cards": world.cards,
                                "products": {k: b.product for k, b in world.boxes.items() if b.product}}
            log.info("sim events: %s", io.events)
        LAST_SUMMARY.clear()
        LAST_SUMMARY.update(summary)
        log.info("RUN SUMMARY %s", summary)
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        io.stop()
        if not args.sim:
            time.sleep(0.05)
        io.close()


if __name__ == "__main__":
    raise SystemExit(main())
