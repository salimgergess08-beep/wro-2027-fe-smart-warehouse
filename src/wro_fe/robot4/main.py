"""Robot 4 "Belt + Claw" entry point.

  Real robot (Raspberry Pi 5):  python3 robot4_mission_1.py          (waits for the start button)
  Simulator on any PC:          python3 robot4_mission_1.py --sim --no-wait --seed 3
"""
from __future__ import annotations

import argparse
import copy
import datetime
import logging
import pathlib
import sys
import time

import yaml

from ..config import DEFAULT_DIR, Config
from ..control.motion import Abort
from ..geometry import Pose
from ..planning.graph import FieldGraph
from . import actions as A
from .missions import MISSIONS, finish

LAST_SUMMARY: dict = {}
PARK_X = 330          # park node: 330 mm from the side wall (the nose then reaches well into the pad)


def load_config(directory=None) -> Config:
    cfg = Config.load(directory)
    d = pathlib.Path(directory or DEFAULT_DIR)
    cfg.robot = yaml.safe_load((d / "robot4.yaml").read_text())
    cfg.pins = yaml.safe_load((d / "pins_robot4.yaml").read_text())
    # Robot 4's park nodes: the original ones are at the wall (robot v3 was only 50 mm long in front)
    f = copy.deepcopy(cfg.field)
    f["stations"]["A"]["start"] = [PARK_X, f["stations"]["A"]["start"][1], 0]
    f["stations"]["C"]["start"] = [f["mat"]["x_size"] - PARK_X, f["stations"]["C"]["start"][1], 180]
    cfg.field = f
    return cfg


def start_pose(cfg: Config, station: str) -> Pose:
    """Rear bumper 5 mm from the side wall, facing into the field."""
    f, g = cfg.field, cfg.robot["geometry"]
    x = g["body_rear"] + 5
    y = f["stations"][station]["start"][1]
    return Pose(x, y, 0.0) if station == "A" else Pose(f["mat"]["x_size"] - x, y, 180.0)


def make_graph(cfg: Config) -> FieldGraph:
    g = cfg.robot["geometry"]
    # bench alignment nodes: corner radius + 22 mm from the bench edge, so the robot can turn there
    gap = g["r_max"] + 22 - g["nose_x"]
    graph = FieldGraph(cfg.field, tip=g["nose_x"], align_gap=gap)
    # side-step directly between neighbouring bench places (no detour through the lane)
    for kind, xs in (("W", cfg.field["workbench_place_x"]), ("P", cfg.field["workbench_product_x"])):
        for i in range(len(xs) - 1):
            graph._edge(f"{kind}{i}", f"{kind}{i + 1}")
    return graph


def build_sim(cfg: Config, mission: int, seed: int, noise: bool = True):
    from ..sim_world import random_world
    from .sim import SimIO4, SimPerception4

    world = random_world(cfg.field, mission, seed)
    io = SimIO4(cfg.robot, start_pose(cfg, world.station), world, noise=noise, seed=seed)
    return io, SimPerception4(io, cfg), world


def run(ctx: A.R4Context, mission: int) -> dict:
    ctx.t_start = ctx.io.now()
    lim = ctx.r["safety"]["run_time_limit_s"]
    ctx.motion.deadline = ctx.t_start + lim - 1.0
    ctx.event("mission_start", mission=mission, robot=4)
    try:
        MISSIONS[mission](ctx)
        ctx.event("mission_end", ok=True)
    except Abort as e:
        ctx.event("mission_end", ok=False, error=str(e))
        if "run ended" not in str(e) and ctx.time_left() > 8:
            finish(ctx)
    ctx.io.stop()
    summary = {"robot": 4, "mission": mission, "ok": sum(1 for d in ctx.done if d.get("ok")),
               "time_s": round(ctx.io.now() - ctx.t_start, 1), "station": ctx.station,
               "blocked": list(ctx.blocked)}
    ctx.event("summary", **summary)
    return summary


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Robot 4 Belt + Claw")
    ap.add_argument("--sim", action="store_true", help="run in the Python simulator")
    ap.add_argument("--mission", type=int, default=None, help="1 = Route Replanning, 2 = Product Classification")
    ap.add_argument("--config", default=None, help="config directory")
    ap.add_argument("--no-wait", action="store_true", help="do not wait for the start button")
    ap.add_argument("--seed", type=int, default=1, help="simulator: field setup + noise seed")
    ap.add_argument("--no-noise", action="store_true", help="simulator: perfect sensors and wheels")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    mission = args.mission or int(cfg.sequence.get("mission", 1))
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    base = pathlib.Path("runs") if args.sim else pathlib.Path(cfg.robot["logging"]["dir"])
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
                        handlers=[logging.StreamHandler(sys.stdout), logging.FileHandler(run_dir / "run.log")])
    log = logging.getLogger("robot4")

    world = None
    if args.sim:
        io, perception, world = build_sim(cfg, mission, args.seed, noise=not args.no_noise)
    else:
        from ..perception import RealPerception
        from .hal import PiIO4

        io = PiIO4(cfg.robot, cfg.pins)
        log.info("hardware: %s", io.health())
        perception = RealPerception(io, cfg, run_dir)

    try:
        v = io.battery_v()
        if v is not None and v < cfg.robot["safety"]["min_battery_v"]:
            log.error("battery low: %.2f V", v)
            io.beep(5)
        if not args.no_wait:
            log.info("READY (Robot 4, mission %d) - press the start button", mission)
            io.beep(2)
            blink = False
            while not io.start_pressed():
                blink = not blink
                io.led(blink)
                io.drive(0, 0)          # keeps the Pico watchdog fed while waiting
                io.sleep(0.1)
            io.led(True)
        # the robot does not know its station yet: start from A's pose; detect_station() corrects it
        motion = A.R4Motion(io, cfg.robot, start_pose(cfg, "A"))
        ctx = A.R4Context(io, cfg, motion, perception, make_graph(cfg), run_dir)
        summary = run(ctx, mission)
        if args.sim:
            from ..sim_world import score

            summary["score"] = score(cfg.field, world, io, io.left_start)
            summary["collisions"] = io.collisions
            summary["run_over"] = io.run_over
            summary["truth"] = {"station": world.station, "blocked": list(world.blocked), "cards": world.cards,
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
