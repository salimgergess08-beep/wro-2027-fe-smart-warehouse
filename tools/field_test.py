"""Stage 3: test single mission steps on the official map (test plan T-F3..T-F12), then full runs.

Put the robot on charging station A or C (rear against the wall, like a real start), then:

    python3 tools/field_test.py station              # T-F3  which station am I on? (side ToF)
    python3 tools/field_test.py startup              # home lift, detect station, leave the pad
    python3 tools/field_test.py cards                # T-F10 read all 5 dot cards (both groups)
    python3 tools/field_test.py cones                # T-F11 find the blocked aisles
    python3 tools/field_test.py products             # T-F12 classify the 4 products on the workbench
    python3 tools/field_test.py pick U5              # T-F7  pick the box of rack unit 5 (and bring it back out)
    python3 tools/field_test.py trip U5 --wb 2       # T-F8  unit 5 -> workbench place 2 (Mission 1 trip)
    python3 tools/field_test.py bench P1 U7          # T-F9  workbench box 1 -> rack unit 7 (Mission 2 trip)
    python3 tools/field_test.py park                 # drive to the nearest charging station
    python3 tools/field_test.py mission 1            # T-R1  full run with the 180 s limit (also: mission 2)

Options: --park (park at the end), --blocked 24|31 (skip cone detection when you KNOW the layout),
--sim [--seed N] (try it in the simulator first). Events and pictures are saved in runs/<time>_field_*/.
Stop the autostart first:  sudo systemctl stop wro-robot
"""
from __future__ import annotations

import argparse
import json
import logging
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from robot_common import make_ctx, new_run_dir, open_robot, setup_logging  # noqa: E402
from wro_fe.control.motion import Abort  # noqa: E402
from wro_fe.geometry import serving_aisle, unit_row, unit_slot, workbench_slot  # noqa: E402
from wro_fe.missions import primitives as P  # noqa: E402
from wro_fe.missions import standard as S  # noqa: E402
from wro_fe.missions.runner import run_mission  # noqa: E402


class _Show(logging.Handler):
    """Print mission events on the screen while the test runs."""
    def emit(self, rec):
        if isinstance(rec.args, dict):
            e = dict(rec.args)
            print(f"  [{e.pop('t', 0):6.1f} s] {e.pop('event', '?'):14s} {json.dumps(e, default=str)}", flush=True)


def blocked_setup(ctx, a):
    if a.blocked:
        b = tuple(int(c) for c in a.blocked)
        ctx.blocked = b
        for k in b:
            ctx.graph.block_aisle(k)
        ctx.event("blocked", aisles=list(b), source="given")
    else:
        S.detect_blocked(ctx)


def unit_arg(s: str, prefix: str) -> int:
    if not s.upper().startswith(prefix):
        raise SystemExit(f"expected {prefix}<number>, got {s}")
    return int(s[len(prefix):])


def run(ctx, a, world) -> None:
    f = ctx.cfg.field
    c = a.cmd
    if c == "station":
        P.detect_station(ctx)
        return
    if c == "mission":                       # the real thing: 180 s limit, parks at the end
        print(run_mission(ctx, int(a.args[0])))
        return
    S.start_up(ctx)
    if c == "startup":
        pass
    elif c == "cards":
        near, far = ("A", "C") if ctx.station == "A" else ("C", "A")
        S.read_orders(ctx, near)
        S.read_orders(ctx, far)
        print("orders (area -> unit):", dict(sorted(ctx.orders.items())))
    elif c == "cones":
        S.detect_blocked(ctx)
    elif c == "products":
        P.navigate(ctx, "L1143")
        ctx.motion.turn_to(90)
        box_xy = [(x, f["workbench"]["y_front"] + 60) for x in f["workbench_product_x"]]
        print("products:", ctx.perception.products(ctx.motion.pose, box_xy))
    elif c in ("pick", "trip"):
        u = unit_arg(a.args[0], "U")
        blocked_setup(ctx, a)
        src = unit_slot(f, u, serving_aisle(f, unit_row(u), ctx.blocked))
        ok = P.pick(ctx, src)
        print(f"pick U{u}: {'OK (box seated)' if ok else 'FAILED (box-seated switch open)'}")
        if ok and c == "trip":
            i = a.wb
            dst = workbench_slot(f, f["workbench_place_x"][i], f"WB{i}", f"W{i}")
            dst.face_y += 10
            print(f"place on workbench {i}:", "OK" if P.place(ctx, dst) else "FAILED")
    elif c == "bench":
        i, u = unit_arg(a.args[0], "P"), unit_arg(a.args[1], "U")
        blocked_setup(ctx, a)
        src = workbench_slot(f, f["workbench_product_x"][i], f"P{i}", f"P{i}")
        src.face_y += 10
        if not P.pick(ctx, src):
            print(f"pick P{i}: FAILED")
        else:
            dst = unit_slot(f, u, serving_aisle(f, unit_row(u), ctx.blocked))
            P.navigate(ctx, dst.node)
            ctx.motion.turn_to(dst.approach_heading)
            if P.unit_occupied(ctx, dst):
                print(f"unit {u} is occupied - not placing")
            else:
                print(f"place in U{u}:", "OK" if P.place(ctx, dst) else "FAILED")
    elif c == "park":
        pass
    if a.park or c == "park":
        P.park(ctx)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["station", "startup", "cards", "cones", "products", "pick", "trip",
                                    "bench", "park", "mission"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--wb", type=int, default=2, help="workbench place 0-4 for 'trip' (2 = centre)")
    ap.add_argument("--blocked", choices=["24", "31"], help="skip cone detection: blocked aisles 2+4 or 3+1")
    ap.add_argument("--park", action="store_true")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--station", choices=["A", "C"], help="simulator: start pad")
    a = ap.parse_args(argv)
    mission = int(a.args[0]) if a.cmd == "mission" else (2 if a.cmd in ("products", "bench") else 1)
    run_dir = new_run_dir("field_" + a.cmd)
    setup_logging(run_dir)
    logging.getLogger("mission").addHandler(_Show())
    cfg, io, perception, world = open_robot(sim=a.sim, mission=mission, seed=a.seed, station=a.station,
                                            run_dir=run_dir)
    ctx = make_ctx(cfg, io, perception, run_dir)
    if not a.sim:
        input(f"'{a.cmd}': robot on a charging pad, rear against the wall; field clear; e-stop in reach. Enter ")
    rc = 0
    try:
        run(ctx, a, world)
    except Abort as e:
        print("ABORTED:", e)
        rc = 1
    except KeyboardInterrupt:
        print("interrupted")
        rc = 1
    finally:
        io.stop()
        if a.sim and world is not None:
            from wro_fe.sim_world import score

            print("simulator truth: station", world.station, "blocked", list(world.blocked),
                  "cards", world.cards, "products", [b.product for k, b in sorted(world.boxes.items()) if b.product],
                  "| collisions", io.collisions, "| run over:", io.run_over)
            if a.cmd == "mission":
                print("score:", score(cfg.field, world, io, io.left_start))
        io.close()
    print(f"events and pictures: {run_dir}")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
