import ast
import pathlib

import pytest

from wro_fe import main as main_mod
from wro_fe.config import Config
from wro_fe.geometry import Pose
from wro_fe.hal.sim_io import SimBox, SimIO
from wro_fe.sim_world import random_world, score

ROOT = pathlib.Path(__file__).resolve().parents[1]
CFG = Config.load()


def test_quadrature_table():
    """The Pico's x4 decoding table must give +1 for one direction and -1 for the other."""
    src = (ROOT / "firmware/pico/main.py").read_text()
    line = next(l for l in src.splitlines() if l.startswith("_QTAB"))
    tab = ast.literal_eval(line.split("=", 1)[1].strip())
    seq = [0b00, 0b01, 0b11, 0b10, 0b00]      # A leads B
    fwd = sum(tab[(a << 2) | b] for a, b in zip(seq, seq[1:]))
    rev = sum(tab[(a << 2) | b] for a, b in zip(seq[::-1], seq[::-1][1:]))
    assert abs(fwd) == 4 and rev == -fwd


def test_firmware_compiles_as_python():
    compile((ROOT / "firmware/pico/main.py").read_text(), "main.py", "exec")


@pytest.mark.parametrize("station", ["A", "C"])
def test_station_detection_by_side_tof(station):
    from wro_fe.control.motion import Motion
    from wro_fe.missions.context import MissionContext
    from wro_fe.missions.primitives import detect_station
    from wro_fe.planning.graph import FieldGraph

    w = random_world(CFG.field, 1, 1)
    w.station = station
    start = Pose(*CFG.field["stations"][station]["start"])
    io = SimIO(CFG.robot, start, w, seed=3)
    m = Motion(io, CFG.robot, Pose(*CFG.field["stations"]["A"]["start"]))   # robot assumes A
    ctx = MissionContext(io, CFG, m, None, FieldGraph(CFG.field))
    assert detect_station(ctx) == station
    assert abs(m.pose.y - start.y) < 15 and m.pose.th == start.th


def test_scorer_mission1_box_on_workbench():
    w = random_world(CFG.field, 1, 5)
    req = f"U{w.cards[1]}"
    wb = CFG.field["workbench"]
    w.boxes[req] = SimBox(1143, wb["y_front"] + 60, wb["top_mm"], 90.0, moved=True)
    s = score(CFG.field, w, None, True)
    assert s["on_workbench"] == 10 and s["requested_removed"] == 3 and s["unrequested_stays"] == 4
    assert s["one_in_wb_zone"] == 10 and s["one_outside_storage"] == 10 and s["total"] == 38


@pytest.mark.parametrize("mission,seed", [(1, 2), (2, 4)])
def test_full_simulated_run(tmp_path, monkeypatch, mission, seed):
    monkeypatch.chdir(tmp_path)
    assert main_mod.main(["--sim", "--no-wait", "--mission", str(mission), "--seed", str(seed)]) == 0
    s = main_mod.LAST_SUMMARY
    assert s["run_over"] is None and s["collisions"] == 0
    assert s["time_s"] <= 180
    assert s["station"] == s["truth"]["station"] and sorted(s["blocked"]) == sorted(s["truth"]["blocked"])
    assert s["score"]["total"] >= 70
