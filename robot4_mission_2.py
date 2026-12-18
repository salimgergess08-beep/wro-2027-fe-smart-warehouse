#!/usr/bin/env python3
"""ROBOT 4 (Belt + Claw) - CODE MISSION 2: Product Classification.

On the robot (Raspberry Pi 5), from the repository folder:
    sudo systemctl stop wro-robot              # stop the autostart program first
    .venv/bin/python robot4_mission_2.py         # waits for the start button
    .venv/bin/python robot4_mission_2.py --no-wait   # starts at once (testing only)

On any PC (simulator, no robot needed):
    python3 robot4_mission_2.py --sim --no-wait --seed 3
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent / "src"))

from wro_fe.robot4.main import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main(["--mission", "2"] + sys.argv[1:]))
