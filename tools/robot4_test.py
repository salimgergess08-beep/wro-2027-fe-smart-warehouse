#!/usr/bin/env python3
"""Robot 4 bring-up and calibration, one actuator or sensor at a time (Pi 5, or --sim on a laptop).

    sudo systemctl stop wro-robot wro-robot4      # nothing else may talk to the Pico
    .venv/bin/python tools/robot4_test.py status            # Pico, IMU, ToF, battery, camera
    .venv/bin/python tools/robot4_test.py home              # lift down + slide back to the switches
    .venv/bin/python tools/robot4_test.py lift 225          # claw box-bottom height in mm (homes first)
    .venv/bin/python tools/robot4_test.py slide 110         # claw slide 0..110 mm (homes first)
    .venv/bin/python tools/robot4_test.py belt 135          # run the belt 135 mm (+ = toward the nose)
    .venv/bin/python tools/robot4_test.py jaws open|close   # claw servo
    .venv/bin/python tools/robot4_test.py servo 75          # raw servo angle (find open/close angles)
    .venv/bin/python tools/robot4_test.py drive 1000        # straight 1000 mm (check wheel size / counts)
    .venv/bin/python tools/robot4_test.py spin 10           # 10 turns on the spot (calibrate the track)
    .venv/bin/python tools/robot4_test.py open lift 0.4     # open-loop duty for 1 s (lift|slide|belt), wiring check
    .venv/bin/python tools/robot4_test.py station           # station detection only (robot on A or C)

Calibration loop: measure with a ruler, then fix config/robot4.yaml (and the same tunable in the
firmware, or send it live: the Pico accepts "C <name> <value>").
"""
from __future__ import annotations

import argparse
import pathlib
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from wro_fe.robot4 import actions as A  # noqa: E402
from wro_fe.robot4 import main as M  # noqa: E402


def open_robot(sim: bool):
    cfg = M.load_config()
    if sim:
        from wro_fe.robot4.sim import SimIO4, SimPerception4
        from wro_fe.sim_world import random_world

        world = random_world(cfg.field, 1, 1)
        io = SimIO4(cfg.robot, M.start_pose(cfg, world.station), world)
        perception = SimPerception4(io, cfg)
    else:
        from wro_fe.perception import RealPerception
        from wro_fe.robot4.hal import PiIO4

        io = PiIO4(cfg.robot, cfg.pins)
        perception = RealPerception(io, cfg, None)
    motion = A.R4Motion(io, cfg.robot, M.start_pose(cfg, "A"))
    ctx = A.R4Context(io, cfg, motion, perception, M.make_graph(cfg), None)
    ctx.t_start = io.now()
    return io, ctx


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="try it in the simulator")
    ap.add_argument("cmd")
    ap.add_argument("args", nargs="*")
    a = ap.parse_args(argv)
    io, ctx = open_robot(a.sim)
    try:
        c, args = a.cmd, a.args
        if c == "status":
            print(io.health() if hasattr(io, "health") else "simulated robot")
            print("telemetry:", io.telemetry())
        elif c == "home":
            A.home_all(ctx)
            print("homed:", io.telemetry())
        elif c == "lift":
            A.home_all(ctx)
            A.claw_to(ctx, float(args[0]))
            print("lift carriage mm:", ctx.motion.tel.lift_mm)
        elif c == "slide":
            A.home_all(ctx)
            A.slide_to(ctx, float(args[0]))
            print("slide mm:", ctx.motion.tel.slide_mm)
        elif c == "belt":
            A.belt_run(ctx, float(args[0]))
            print("belt done - measure how far a box moved; fix belt.speed in robot4.yaml if needed")
        elif c == "jaws":
            A.jaws(ctx, close=args[0] == "close")
        elif c == "servo":
            io.servo(float(args[0]))
            if not a.sim:
                time.sleep(0.5)
        elif c == "drive":
            d = float(args[0])
            ctx.motion.drive_distance(abs(d), 200 if d > 0 else -200, timeout_s=30)
            print("odometry says:", round(ctx.motion.odom.travelled), "mm")
        elif c == "spin":
            # encoders only (no IMU): the turn the robot BELIEVES it made from the track in robot4.yaml
            n = float(args[0])
            g = ctx.r["geometry"]
            k = 3.14159265 * g["wheel_d"] / g["counts_per_rev"]
            t0 = io.telemetry()
            while True:
                t = ctx.motion.tel
                ang = ((t.enc_r - t0.enc_r) - (t.enc_l - t0.enc_l)) * k / g["track"] * 57.29578
                if ang >= n * 360:
                    break
                ctx.motion.tick(0, 120 if n * 360 - ang > 30 else 40)
            ctx.motion.halt()
            print(f"stopped after {n:g} turns by the encoders. Look at the robot: it should face exactly "
                  "the start direction. Turned LESS -> increase geometry.track; MORE -> decrease it.")
        elif c == "open":
            if not hasattr(io, "send"):
                print("open-loop duty only exists on the real robot")
                return 0
            t_end = io.now() + 1.0
            while io.now() < t_end:
                io.send(f"M {args[0]} {float(args[1])}")
                ctx.motion.tick(0, 0)
            io.stop()
        elif c == "station":
            print("station:", A.detect_station(ctx), ctx.motion.pose)
        else:
            ap.error(f"unknown command {c}")
    finally:
        io.stop()
        io.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
