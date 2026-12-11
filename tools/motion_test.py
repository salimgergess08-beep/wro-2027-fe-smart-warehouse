"""Stage 2: motion tests on the floor (test plan T-M1..T-M6). Results + CSV logs in runs/.

    python3 tools/motion_test.py spin [--turns 10]     # T-M1 calibrate the track width (wheel distance)
    python3 tools/motion_test.py straight [--mm 2000]  # T-M2 drive straight, then measure the real distance
    python3 tools/motion_test.py square [--mm 1000 --laps 3]   # T-M3 odometry square
    python3 tools/motion_test.py turns                 # T-M4 turn accuracy (90, 180, -90, 0)
    python3 tools/motion_test.py shift [--mm 12]       # T-M5 sideways shift used for fork alignment
    python3 tools/motion_test.py drift [--s 180]       # T-M6 IMU drift at rest
    python3 tools/motion_test.py step [--v 300]        # wheel-speed step response (PI tuning), CSV
Add --sim to any of them to try it in the simulator.

Space needed: about 2.5 x 1.5 m of flat floor (the official mat is ideal). Battery charged.
Stop the autostart first:  sudo systemctl stop wro-robot
"""
from __future__ import annotations

import argparse
import csv
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from robot_common import make_ctx, new_run_dir, open_robot, setup_logging  # noqa: E402
from wro_fe.geometry import Pose, wrap_deg  # noqa: E402


def ask_mm(prompt: str, sim: bool) -> float | None:
    if sim:
        return None
    s = input(f">> {prompt} (mm, Enter to skip): ").strip()
    try:
        return float(s)
    except ValueError:
        return None


def t_spin(ctx, a):
    """Spin on the spot N times (IMU decides when), compare with the encoders -> real track width."""
    io, m = ctx.io, ctx.motion
    if io.yaw_deg() is None:
        print("needs the IMU (BNO085) - run hw_check imu first")
        return
    tel0 = io.telemetry()
    yaw_total = 0.0
    last = io.yaw_deg()
    for k in range(a.turns * 4):
        m.turn_to(wrap_deg(m.pose.th + 90), tol_deg=0.5)
        y = io.yaw_deg()
        yaw_total += wrap_deg(y - last)
        last = y
    m.halt()
    tel1 = io.telemetry()
    dl = (tel1.enc_l - tel0.enc_l) * io.mm_per_count
    dr = (tel1.enc_r - tel0.enc_r) * io.mm_per_count
    track_cfg = ctx.cfg.robot["geometry"]["track"]
    enc_deg = math.degrees((dr - dl) / track_cfg)
    track_true = track_cfg * enc_deg / yaw_total
    print(f"IMU: {yaw_total:.1f} deg   encoders (track {track_cfg}): {enc_deg:.1f} deg")
    print(f"=> real track width = {track_true:.1f} mm")
    print(f"   set geometry.track: {track_true:.1f} in config/robot.yaml and P['track_mm'] in "
          f"firmware/pico/main.py (or send 'C track_mm {track_true:.1f}' for a quick try)")
    print("   pass criterion T-M1: IMU and encoder heading agree within 1 % after the correction")


def t_straight(ctx, a):
    m = ctx.motion
    p0 = m.pose
    d = m.drive_distance(a.mm, a.speed)
    m.halt()
    p1 = m.pose
    lat = -(p1.x - p0.x) * math.sin(math.radians(p0.th)) + (p1.y - p0.y) * math.cos(math.radians(p0.th))
    print(f"odometry: {d:.0f} mm forward, {lat:+.1f} mm sideways, heading change {wrap_deg(p1.th - p0.th):+.2f} deg")
    real = ask_mm("Measure the REAL distance driven", a.sim)
    if real:
        err = 100 * (d - real) / real
        print(f"distance error {err:+.2f} %  (T-M2: < 1 %)")
        if abs(err) > 1:
            k = ctx.cfg.robot["geometry"]["counts_per_rev"] * d / real
            print(f"   -> set geometry.counts_per_rev: {k:.1f} (or wheel_d) in robot.yaml")
    side = ask_mm("Measure the SIDEWAYS drift (+ = left)", a.sim)
    if side is not None:
        print(f"real sideways {side:+.0f} mm  (T-M2: < 10 mm over 2 m)")


def t_square(ctx, a):
    m = ctx.motion
    p0 = m.pose
    s = a.mm
    corners = [(s, 0), (s, s), (0, s), (0, 0)]
    for _ in range(a.laps):
        for cx, cy in corners:
            tgt = Pose(*p0.to_world(cx, cy), 0)
            m.go_to(tgt, a.speed)
    m.turn_to(p0.th)
    m.halt()
    p1 = m.pose
    print(f"odometry end error: {math.hypot(p1.x - p0.x, p1.y - p0.y):.1f} mm, heading {wrap_deg(p1.th - p0.th):+.2f} deg")
    real = ask_mm("Measure the REAL distance between the start mark and the robot now", a.sim)
    if real is not None:
        print(f"real end error {real:.0f} mm  (T-M3: < 40 mm after {a.laps} laps)")


def t_turns(ctx, a):
    m = ctx.motion
    th0 = m.pose.th
    for rel in (90, 180, -90, 0):
        m.turn_to(wrap_deg(th0 + rel))
        m.halt(0.3)
        err = wrap_deg(m.pose.th - (th0 + rel))
        print(f"turn to {rel:+4d}: final error {err:+.2f} deg  (T-M4: < 1 deg)")


def t_shift(ctx, a):
    m = ctx.motion
    p0 = m.pose
    m.shift_sideways(a.mm)
    m.halt()
    p1 = m.pose
    lat = -(p1.x - p0.x) * math.sin(math.radians(p0.th)) + (p1.y - p0.y) * math.cos(math.radians(p0.th))
    print(f"odometry sideways {lat:+.1f} mm (asked {a.mm:+.1f}), heading change {wrap_deg(p1.th - p0.th):+.2f} deg")
    real = ask_mm("Measure the REAL sideways shift", a.sim)
    if real is not None:
        print(f"real {real:+.1f} mm  (T-M5: {a.mm:+.1f} +- 2.5 mm)")


def t_drift(ctx, a):
    io = ctx.io
    y0 = io.yaw_deg()
    if y0 is None:
        print("needs the IMU")
        return
    t_end = io.now() + a.s
    while io.now() < t_end:
        ctx.motion.tick(0, 0)
    d = wrap_deg(io.yaw_deg() - y0)
    print(f"IMU drift {d:+.2f} deg in {a.s:.0f} s  (T-M6: < 1 deg in 180 s)")


def t_step(ctx, a, run_dir):
    """Speed steps 0 -> v -> 0 -> -v -> 0 with the raw Pico speed loop; log v_l, v_r at 50 Hz."""
    io = ctx.io
    rows = []
    t0 = io.now()
    for v in (0, a.v, 0, -a.v, 0):
        t_end = io.now() + 1.5
        while io.now() < t_end:
            io.drive(v, 0)
            io.sleep(0.02)
            t = io.telemetry()
            rows.append((round(io.now() - t0, 3), v, t.v_l, t.v_r))
    io.stop()
    path = run_dir / "step_response.csv"
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "target", "v_left", "v_right"])
        w.writerows(rows)
    seg = [r for r in rows if r[1] == a.v]
    if seg:
        t_on = seg[0][0]
        rise = next((r[0] - t_on for r in seg if min(r[2], r[3]) > 0.9 * a.v), None)
        peak = max(max(r[2], r[3]) for r in seg)
        print(f"rise time to 90 %: {rise if rise is None else round(rise, 3)} s,  overshoot {100 * (peak - a.v) / a.v:+.0f} %")
        print("good: rise < 0.3 s and overshoot < 10 %. Too slow -> raise kff/kp; overshoot -> lower ki")
    print(f"CSV: {path}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("test", choices=["spin", "straight", "square", "turns", "shift", "drift", "step"])
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--turns", type=int, default=10)
    ap.add_argument("--mm", type=float, default=None)
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--speed", type=float, default=300)
    ap.add_argument("--s", type=float, default=180)
    ap.add_argument("--v", type=float, default=300)
    a = ap.parse_args(argv)
    if a.mm is None:
        a.mm = {"straight": 2000, "square": 1000, "shift": 12}.get(a.test, 0)
    run_dir = new_run_dir("motion_" + a.test)
    setup_logging(run_dir)
    cfg, io, perception, _ = open_robot(sim=a.sim, camera=False, run_dir=run_dir)
    # start in the open middle of the mat in the simulator (on the robot: wherever it stands)
    ctx = make_ctx(cfg, io, perception, run_dir, Pose(1143, 1700, 0) if a.sim else Pose(0, 0, 0))
    if a.sim:
        io.true = Pose(1143, 1700, 0)
        io.start = Pose(1143, 1700, 0)
        io.start_th = 0
        if a.test in ("square", "straight"):       # the sim field has racks: use a safe size
            a.mm = min(a.mm, 600 if a.test == "square" else 900)
    if not a.sim:
        input(f"Test '{a.test}': robot on the floor, area clear, e-stop in reach. Enter to start ")
    try:
        {"spin": t_spin, "straight": t_straight, "square": t_square, "turns": t_turns,
         "shift": t_shift, "drift": t_drift}.get(a.test, lambda c, x: t_step(c, x, run_dir))(ctx, a)
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        io.stop()
        io.close()
    print(f"log: {run_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
