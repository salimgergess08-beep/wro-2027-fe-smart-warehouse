"""Shared helpers for the bring-up tools (hw_check, teleop, motion_test, field_test).

    from robot_common import open_robot, make_ctx

open_robot(sim=False) -> the real robot (PiIO from config/pins.yaml)
open_robot(sim=True)  -> the simulator with the same API, so every tool can be tried on a laptop.
"""
from __future__ import annotations

import datetime
import logging
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from wro_fe.config import Config  # noqa: E402
from wro_fe.control.motion import Motion  # noqa: E402
from wro_fe.geometry import Pose  # noqa: E402
from wro_fe.missions.context import MissionContext  # noqa: E402
from wro_fe.planning.graph import FieldGraph  # noqa: E402


def setup_logging(run_dir: pathlib.Path, verbose: bool = False) -> None:
    root = logging.getLogger()
    for h in list(root.handlers):
        root.removeHandler(h)
    logging.basicConfig(level=logging.DEBUG if verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(run_dir / "tool.log"), logging.StreamHandler(sys.stderr)])
    if not verbose:   # keep the terminal readable: only warnings on screen, everything in the file
        root.handlers[1].setLevel(logging.WARNING)


def new_run_dir(name: str) -> pathlib.Path:
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    d = ROOT / "runs" / f"{stamp}_{name}"
    d.mkdir(parents=True, exist_ok=True)
    return d


def _add_bench_api(io, cfg) -> None:
    """Give the simulator the extra bring-up methods of PiIO (send, health, status, acks)."""
    io.status = {k: "ok (simulated)" for k in ("gpio", "pico_uart", "pico", "i2c", "imu", "ina219",
                                               "tof_front", "tof_left", "tof_right")}
    io.status["camera"] = "not simulated"
    io.heartbeat_enabled = True
    io.acks = []
    v_max = 750.0
    track = cfg.robot["geometry"]["track"]

    def send(line: str) -> None:
        p = line.split()
        if not p:
            return
        c = p[0]
        if c == "V":
            io.drive(float(p[1]), float(p[2]))
        elif c == "D":
            vl, vr = float(p[1]) * v_max, float(p[2]) * v_max
            io.drive((vl + vr) / 2, math.degrees((vr - vl) / track))
        elif c == "X":
            io.stop()
            io.acks.append("A X")
        elif c == "H":
            io.lift_home()
            io.acks.append("A H")
        elif c == "L":
            io.lift_to(float(p[1]), float(p[2]) if len(p) > 2 else None)
            io.acks.append("A L")
        elif c == "I":
            io.acks.append(f"A I fw=sim track={track:.1f} mmpc={io.mm_per_count:.5f}")
        elif c == "P":
            io.acks.append("A P")

    def health() -> dict:
        t = io.telemetry()
        return {"status": dict(io.status), "pico_alive": True, "battery_v": io.battery_v(),
                "yaw": io.yaw_deg(), "tof": {k: io.tof_mm(k) for k in ("front", "left", "right")},
                "estop": t.estop, "lift_homed": t.lift_homed, "motor_fault": t.motor_fault}

    io.send = send
    io.health = health
    io.battery_a = lambda: 0.8


def open_robot(sim: bool = False, mission: int = 1, seed: int = 1, station: str | None = None,
               camera: bool = True, run_dir: pathlib.Path | None = None):
    """Return (cfg, io, perception, world). world is None on the real robot."""
    cfg = Config.load()
    if sim:
        from wro_fe.main import build_sim
        from wro_fe.sim_world import start_pose

        io, perception, world = build_sim(cfg, mission, seed)
        if station and station != world.station:          # put the simulated robot on the asked pad
            world.station = station
            p = start_pose(cfg.field, world)
            io.true = Pose(p.x, p.y, p.th)
            io.start = Pose(p.x, p.y, p.th)
            io.start_th = p.th
        _add_bench_api(io, cfg)
        return cfg, io, perception, world
    from wro_fe.hal.pi_io import PiIO
    from wro_fe.perception import RealPerception

    io = PiIO(cfg.robot, cfg.pins or None, camera=camera)
    return cfg, io, RealPerception(io, cfg, run_dir), None


def acks(io) -> list:
    """Acknowledgements from the Pico ("A ..." / "E ..." lines)."""
    return io.link.acks if getattr(io, "link", None) is not None else getattr(io, "acks", [])


def make_ctx(cfg, io, perception, run_dir, start: Pose | None = None) -> MissionContext:
    """A mission context WITHOUT the 180 s limit (for tests of single steps)."""
    start = start or Pose(*cfg.field["stations"]["A"]["start"])
    motion = Motion(io, cfg.robot, start)
    graph = FieldGraph(cfg.field, tip=cfg.robot["geometry"]["tine_x1"])
    ctx = MissionContext(io, cfg, motion, perception, graph, run_dir)
    ctx.t_start = io.now()
    return ctx


def wait_until(io, cond, timeout_s: float, dt: float = 0.02) -> bool:
    """Poll cond() until it is true or the time runs out (works on the robot and in the sim)."""
    t_end = io.now() + timeout_s
    while io.now() < t_end:
        if cond():
            return True
        io.sleep(dt)
    return bool(cond())


def hold(io, line: str, seconds: float, hz: float = 25.0) -> None:
    """Repeat a raw Pico command (e.g. 'D 0.3 0') so its watchdog stays fed."""
    t_end = io.now() + seconds
    while io.now() < t_end:
        io.send(line)
        io.sleep(1.0 / hz)
