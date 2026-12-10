import ast
import pathlib

from wro_fe import main as main_mod
from wro_fe.main import main

ROOT = pathlib.Path(__file__).resolve().parents[1]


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


def test_full_simulated_run(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert main(["--sim", "--no-wait", "--seed", "2"]) == 0
    s = main_mod.LAST_SUMMARY
    assert s["attempted"] == 2 and s["served"] >= 1 and s["time_s"] <= 180
