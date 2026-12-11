"""Drive the robot with the keyboard (over SSH) - first floor tests, moving it around the map.

    python3 tools/teleop.py            # the robot  (stop the autostart first: sudo systemctl stop wro-robot)
    python3 tools/teleop.py --sim      # try it on a laptop

Keys (hold a key = keep moving; release = the robot stops after 0.3 s):
    w / s      forward / backward          a / d   turn left / right on the spot
    + / -      speed up / down (100-600 mm/s)
    space      STOP everything
    h          home the lift                r / f   lift up / down 10 mm
    1 2 3      fork for: workbench pick (48 mm) / travel (170 mm) / rack shelf pick (228 mm)
    p          save a camera picture        b       beep
    o          reset the shown position to the A start pose
    q          quit
The screen shows the battery, ToF distances, IMU heading, wheel speeds, lift and the position
from odometry. The e-stop always works.
"""
from __future__ import annotations

import argparse
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from robot_common import new_run_dir, open_robot, setup_logging  # noqa: E402
from wro_fe.control.odometry import Odometry  # noqa: E402
from wro_fe.geometry import Pose  # noqa: E402

HOLD_S = 0.3


class Teleop:
    def __init__(self, io, cfg, run_dir):
        self.io, self.cfg, self.run_dir = io, cfg, run_dir
        g = cfg.robot["geometry"]
        self.lift_cfg = cfg.robot["lift"]
        self.odom = Odometry(Pose(*cfg.field["stations"]["A"]["start"]), g["track"], io.mm_per_count)
        self.speed = 200.0
        self.v = self.w = 0.0
        self.last_key = 0.0
        self.carriage = 0.0
        self.msg = "ready"

    def tine(self, underside_mm: float) -> None:
        self.carriage = max(0.0, min(self.lift_cfg["travel"], underside_mm - self.lift_cfg["tine_offset"]))
        self.io.lift_to(self.carriage)

    def key(self, k: str) -> bool:
        now = self.io.now()
        if k in "wsad":
            self.last_key = now
            self.v = {"w": self.speed, "s": -self.speed}.get(k, 0.0)
            self.w = {"a": 90.0, "d": -90.0}.get(k, 0.0)
        elif k == "+":
            self.speed = min(600, self.speed + 100)
        elif k == "-":
            self.speed = max(100, self.speed - 100)
        elif k == " ":
            self.v = self.w = 0.0
            self.io.stop()
            self.msg = "STOP"
        elif k == "h":
            self.io.lift_home()
            self.carriage = 0.0
            self.msg = "homing lift"
        elif k in "rf":
            self.carriage = max(0.0, min(self.lift_cfg["travel"], self.carriage + (10 if k == "r" else -10)))
            self.io.lift_to(self.carriage)
        elif k in "123":
            t = {"1": 45 + self.lift_cfg["insert_gap"], "2": self.lift_cfg["travel_height"],
                 "3": 225 + self.lift_cfg["insert_gap"]}[k]
            self.tine(t)
            self.msg = f"tine to {t:.1f} mm"
        elif k == "p":
            f = self.io.frame(hires=False)
            if f is not None:
                import cv2

                path = self.run_dir / f"teleop_{time.time():.0f}.jpg"
                cv2.imwrite(str(path), f)
                self.msg = f"saved {path.name}"
            else:
                self.msg = "no camera"
        elif k == "b":
            self.io.beep(1)
        elif k == "o":
            self.odom = Odometry(Pose(*self.cfg.field["stations"]["A"]["start"]), self.odom.track, self.io.mm_per_count)
        elif k == "q":
            return False
        return True

    def step(self) -> None:
        if self.io.now() - self.last_key > HOLD_S:
            self.v = self.w = 0.0
        self.io.drive(self.v, self.w)
        self.io.sleep(0.04)
        t = self.io.telemetry()
        self.odom.update(t.enc_l, t.enc_r, self.io.yaw_deg())

    def status_lines(self) -> list[str]:
        t = self.io.telemetry()
        p = self.odom.pose
        tof = {k: self.io.tof_mm(k) for k in ("left", "front", "right")}
        fmt = lambda v: "  -- " if v is None else f"{v:5.0f}"  # noqa: E731
        bv = self.io.battery_v()
        yaw = self.io.yaw_deg()
        flags = [n for n, on in (("E-STOP", t.estop), ("MOTOR FAULT", t.motor_fault), ("watchdog", t.watchdog),
                                 ("box seated", t.box_seated), ("lift homed", t.lift_homed)) if on]
        return [
            "WRO FE teleop   w/s/a/d drive  +/- speed  space STOP  h home  r/f lift  1/2/3 fork  p photo  q quit",
            "",
            f"speed setting {self.speed:4.0f} mm/s     command v {self.v:+5.0f} mm/s  w {self.w:+4.0f} deg/s",
            f"wheels  L {t.v_l:+6.0f}  R {t.v_r:+6.0f} mm/s      encoders L {t.enc_l:+8d}  R {t.enc_r:+8d}",
            f"lift    {t.lift_mm:6.1f} mm (tine {t.lift_mm + self.lift_cfg['tine_offset']:5.1f} mm)"
            f"   target {self.carriage:5.1f}",
            f"ToF     left {fmt(tof['left'])}   front {fmt(tof['front'])}   right {fmt(tof['right'])}  mm",
            f"IMU yaw {'--' if yaw is None else f'{yaw:+7.1f}'} deg     battery {'--' if bv is None else f'{bv:5.2f}'} V",
            f"pose    x {p.x:7.0f}  y {p.y:7.0f}  heading {p.th:+6.1f}   (odometry from the A start pose)",
            "flags   " + (", ".join(flags) or "-"),
            "",
            self.msg,
        ]


def run_curses(tp: Teleop) -> None:
    import curses

    def loop(scr):
        curses.curs_set(0)
        scr.nodelay(True)
        while True:
            k = scr.getch()
            while k != -1:
                if 0 <= k < 256 and not tp.key(chr(k)):
                    return
                k = scr.getch()
            tp.step()
            scr.erase()
            for i, line in enumerate(tp.status_lines()):
                scr.addstr(i, 0, line[: curses.COLS - 1])
            scr.refresh()

    curses.wrapper(loop)


def run_script(tp: Teleop, keys: str, dt: float = 0.1) -> None:
    """Non-interactive: feed one key every dt seconds (used by the tests)."""
    for ch in keys:
        if not tp.key(ch):
            break
        t_end = tp.io.now() + dt
        while tp.io.now() < t_end:
            tp.step()
    print("\n".join(tp.status_lines()))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--keys", help="non-interactive key script, e.g. 'hwwww  q'")
    a = ap.parse_args(argv)
    run_dir = new_run_dir("teleop")
    setup_logging(run_dir)
    cfg, io, _, _ = open_robot(sim=a.sim, run_dir=run_dir)
    tp = Teleop(io, cfg, run_dir)
    try:
        run_script(tp, a.keys) if a.keys else run_curses(tp)
    finally:
        io.stop()
        io.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
