#!/usr/bin/env python3
"""CODE MISSION 2 – Product Classification (WRO 2027 Future Engineers, Smart Warehouse).

On the robot (Raspberry Pi 5), from the repository folder:
    sudo systemctl stop wro-robot          # stop the autostart program first
    python3 code_mission_2.py              # waits for the start button, then runs Mission 2
    python3 code_mission_2.py --no-wait    # starts at once (testing only)

On any PC (simulator, no robot needed):
    python3 code_mission_2.py --sim --no-wait --seed 3

For the competition, the robot runs this mission at power-on after:
    sudo bash deploy/competition_mode.sh on 2
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent / "src"))

from wro_fe.main import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main(["--mission", "2"] + sys.argv[1:]))
