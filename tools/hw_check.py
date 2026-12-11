"""Stage 1 bring-up: check every component of the built robot, one by one (test plan T-B1..T-B8).

    python3 tools/hw_check.py                    # all checks, asks you to do things (press, turn...)
    python3 tools/hw_check.py --only motors,lift # some checks
    python3 tools/hw_check.py --list             # names of the checks
    python3 tools/hw_check.py --sim --yes        # dry run on a laptop (simulator, no questions)

Before running: robot ON THE STAND (wheels off the ground), battery charged, e-stop released,
Pico flashed (tools/flash_pico.sh), the autostart service stopped:  sudo systemctl stop wro-robot

Every check prints PASS / FAIL / SKIP and, on a failure, WHAT TO CHECK. A report is written to
runs/<time>_hwcheck/report.txt. Exit code 1 if anything failed.
"""
from __future__ import annotations

import argparse
import pathlib
import subprocess
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from robot_common import acks, hold, new_run_dir, open_robot, setup_logging, wait_until  # noqa: E402

PASS, FAIL, SKIP = "PASS", "FAIL", "SKIP"


class Checker:
    def __init__(self, io, cfg, run_dir, sim: bool, yes: bool):
        self.io, self.cfg, self.run_dir, self.sim, self.yes = io, cfg, run_dir, sim, yes
        self.results: list[tuple[str, str, str]] = []

    # ------------------------------------------------------------ helpers
    def say(self, text: str) -> None:
        print("   " + text, flush=True)

    def ask(self, question: str) -> bool | None:
        """Yes/no question to the person at the robot. None = cannot ask (--yes or --sim)."""
        if self.yes or self.sim:
            return None
        a = input(f"   >> {question} [y/n] ").strip().lower()
        return a.startswith("y")

    def enter(self, text: str) -> bool:
        if self.yes or self.sim:
            return False
        input(f"   >> {text}  (press Enter) ")
        return True

    def tel(self):
        return self.io.telemetry()

    # ------------------------------------------------------------ checks
    def check_system(self):
        """Pi model, power (no under-voltage), temperature, interfaces enabled."""
        if self.sim:
            return SKIP, "simulator"
        model = pathlib.Path("/proc/device-tree/model").read_text(errors="ignore").strip("\x00\n")
        notes, ok = [model], True
        try:
            thr = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True).stdout.strip()
            temp = subprocess.run(["vcgencmd", "measure_temp"], capture_output=True, text=True).stdout.strip()
            notes += [thr, temp]
            if thr and not thr.endswith("=0x0"):
                ok = False
                notes.append("under-voltage/throttling seen: check the 5 V regulator, wires (18 AWG), "
                             "usb_max_current_enable=1 and PSU_MAX_CURRENT=5000")
        except FileNotFoundError:
            notes.append("vcgencmd not found")
        cfgtxt = pathlib.Path("/boot/firmware/config.txt")
        text = cfgtxt.read_text() if cfgtxt.exists() else ""
        for need in ("dtparam=i2c_arm=on", "dtparam=uart0=on", "usb_max_current_enable=1"):
            if need not in text:
                ok = False
                notes.append(f"missing in config.txt: {need}  (run: sudo bash deploy/setup_pi.sh)")
        return (PASS if ok else FAIL), "; ".join(notes)

    def check_components(self):
        """Did every driver start? (UART, GPIO, I2C devices, camera)."""
        st = self.io.status
        bad = {k: v for k, v in st.items() if not v.startswith("ok") and "not simulated" not in v}
        for k, v in sorted(st.items()):
            self.say(f"{k:10s} {v}")
        if bad:
            return FAIL, "failed: " + ", ".join(bad) + "  -> see docs/07_bringup_guide.md 'Troubleshooting'"
        return PASS, f"{len(st)} components started"

    def check_i2c(self):
        """All I2C addresses present after start-up: INA219 0x40, BNO085 0x4A, ToF 0x30/0x31/0x32."""
        if self.sim:
            return SKIP, "simulator"
        a = self.cfg.pins["i2c"]
        want = {a["power_ina219"]: "INA219", a["imu_bno085"]: "BNO085"}
        want.update({addr: f"ToF {k}" for k, addr in a["tof"].items()})
        i2c = getattr(self.io, "_i2c", None)
        if i2c is None:
            return FAIL, "I2C bus not open (dtparam=i2c_arm=on? SDA=pin 3, SCL=pin 5, 3.3 V on pin 1)"
        for _ in range(50):
            if i2c.try_lock():
                break
            time.sleep(0.01)
        try:
            found = set(i2c.scan())
        finally:
            i2c.unlock()
        self.say("found: " + " ".join(f"0x{x:02X}" for x in sorted(found)))
        missing = [f"{n} (0x{x:02X})" for x, n in want.items() if x not in found]
        if 0x29 in found:
            missing.append("a ToF is still at 0x29: its XSHUT wire is not connected to the right GPIO")
        return (FAIL, "missing: " + ", ".join(missing)) if missing else (PASS, "all 5 devices answer")

    def check_power(self):
        """Battery voltage from the INA219 (3S LiPo: 12.6 V full, 10.2 V = stop and charge)."""
        v = self.io.battery_v()
        if v is None:
            return FAIL, "no reading: INA219 missing or VIN+/VIN- not in the battery line"
        a = self.io.battery_a() if hasattr(self.io, "battery_a") else None
        txt = f"{v:.2f} V" + (f", {a:.2f} A" if a is not None else "")
        if v < self.cfg.robot["safety"]["min_battery_v"]:
            return FAIL, txt + " - battery too low: charge it"
        if v > 12.8:
            return FAIL, txt + " - above 12.6 V: wrong battery or INA219 calibration?"
        return PASS, txt

    def check_pico(self):
        """Pico answers on the UART, firmware version, telemetry at ~50 Hz."""
        h = self.io.health()
        if not h["pico_alive"]:
            return FAIL, ("no telemetry: flash firmware/pico/main.py (tools/flash_pico.sh); Pi pin 8 (TX) -> "
                          "Pico GP1, Pi pin 10 (RX) <- Pico GP0, common GND; dtparam=uart0=on")
        n0 = len(acks(self.io))
        self.io.send("I")
        got = wait_until(self.io, lambda: any(a.startswith("A I") for a in acks(self.io)[n0:]), 1.0)
        info = next((a for a in acks(self.io)[n0:] if a.startswith("A I")), "no answer to 'I'")
        stamps = set()
        t_end = self.io.now() + 1.0
        while self.io.now() < t_end:
            stamps.add(self.tel().t_ms)
            self.io.sleep(0.005)
        rate = len(stamps)
        if not got:
            return FAIL, "telemetry ok but no reply to 'I': old firmware? re-flash firmware/pico/main.py"
        if rate < 40:
            return FAIL, f"{info}; telemetry only {rate}/s (expected 50): loose RX wire or wrong baud"
        return PASS, f"{info}; telemetry {rate}/s"

    def check_estop(self):
        """Press the e-stop: the Pico must see the motor power disappear (flag bit 6)."""
        if self.sim or self.yes:
            return SKIP, "needs a person"
        if self.tel().estop:
            return FAIL, "e-stop already reads PRESSED: release it (twist) - or VMOT sense divider on GP28 wrong"
        self.say("Press the EMERGENCY STOP now (you have 15 s)...")
        if not wait_until(self.io, lambda: self.tel().estop, 15):
            return FAIL, "not seen: e-stop must break VMOT; check the 47k/10k divider to Pico GP28"
        self.say("Seen. Now RELEASE it (twist the mushroom)...")
        if not wait_until(self.io, lambda: not self.tel().estop, 15):
            return FAIL, "still reads pressed after release"
        return PASS, "pressed and released correctly"

    def check_ui(self):
        """Buzzer, button LED and the start button."""
        if self.sim or self.yes:
            return SKIP, "needs a person"
        self.io.beep(2)
        time.sleep(0.5)
        heard = self.ask("Did you hear 2 beeps?")
        for _ in range(6):
            self.io.led(True); time.sleep(0.25); self.io.led(False); time.sleep(0.25)
        seen = self.ask("Did the start-button LED blink 6 times?")
        self.say("Press the START button now (10 s)...")
        pressed = wait_until(self.io, self.io.start_pressed, 10)
        notes = []
        if not heard:
            notes.append("buzzer: GPIO13 (pin 33) -> piezo -> GND")
        if not seen:
            notes.append("LED: GPIO6 (pin 31) -> LED+ ; LED- -> GND")
        if not pressed:
            notes.append("button: GPIO5 (pin 29) -> button -> GND")
        return (PASS, "beep, LED and button ok") if not notes else (FAIL, "; ".join(notes))

    def check_tof(self):
        """Live readings of the 3 distance sensors; then hand test to prove left/right/front are not swapped."""
        names = ("front", "left", "right")
        seen = {k: [] for k in names}
        t_end = self.io.now() + 2.0
        while self.io.now() < t_end:
            for k in names:
                v = self.io.tof_mm(k)
                if v is not None:
                    seen[k].append(v)
            self.io.sleep(0.05)
        for k in names:
            vals = seen[k]
            self.say(f"{k:5s}: " + (f"{len(vals)} readings, median {sorted(vals)[len(vals)//2]:.0f} mm"
                                    if vals else "no reading (nothing within ~3.6 m, or sensor dead)"))
        dead = [k for k in names if self.io.status.get(f"tof_{k}", "").startswith("FAILED")]
        if dead:
            return FAIL, "not started: " + ", ".join(dead) + " (check its XSHUT GPIO and 3.3 V/GND)"
        if self.sim or self.yes:
            return PASS, "all 3 report (hand test needs a person)"
        swapped = []
        for k in names:
            self.say(f"Hold your hand about 10 cm in front of the {k.upper()} sensor (10 s)...")
            ok = wait_until(self.io, lambda k=k: (self.io.tof_mm(k) or 9999) < 200, 10)
            others = [o for o in names if o != k and (self.io.tof_mm(o) or 9999) < 200]
            if not ok or others:
                swapped.append(f"{k} (closest was {others or 'none'})")
            self.enter("Take your hand away")
        if swapped:
            return FAIL, "wrong sensor responded: " + ", ".join(swapped) + " -> swap XSHUT wires or the names in pins.yaml"
        return PASS, "all 3 respond and are in the right place"

    def check_imu(self):
        """Heading drift at rest (< 0.5 deg in 3 s) and the sign: turning LEFT must increase the yaw."""
        y0 = self.io.yaw_deg()
        if y0 is None:
            return FAIL, "no yaw: BNO085 not started (I2C 0x4A? try i2c frequency 100000 in pins.yaml)"
        self.io.sleep(3.0)
        drift = abs(((self.io.yaw_deg() or y0) - y0 + 180) % 360 - 180)
        if drift > 0.5:
            return FAIL, f"drift {drift:.2f} deg in 3 s at rest (robot moving? IMU loose?)"
        if self.sim or self.yes:
            return PASS, f"drift {drift:.2f} deg / 3 s (turn test needs a person)"
        a = self.io.yaw_deg()
        self.enter("Lift the robot off the stand, turn it about 90 deg to the LEFT (counter-clockwise from above), put it down")
        d = ((self.io.yaw_deg() or a) - a + 180) % 360 - 180
        if 60 < d < 120:
            return PASS, f"drift {drift:.2f} deg / 3 s; left turn read as {d:+.0f} deg"
        if -120 < d < -60:
            return FAIL, f"left turn read as {d:+.0f} deg: sign reversed (IMU mounted upside down?)"
        return FAIL, f"left turn read as {d:+.0f} deg (expected about +90)"

    def check_camera(self):
        """A video frame and a high-resolution still, saved for you to look at."""
        f = self.io.frame()
        if f is None:
            return (SKIP, "simulator has no camera") if self.sim else \
                (FAIL, "no frame: ribbon cable (contacts facing the right way), camera_auto_detect=1, 'rpicam-hello'")
        import cv2

        cv2.imwrite(str(self.run_dir / "camera_video.jpg"), f)
        hi = self.io.frame(hires=True)
        if hi is not None:
            cv2.imwrite(str(self.run_dir / "camera_still.jpg"), hi)
        m = float(f.mean())
        txt = f"video {f.shape[1]}x{f.shape[0]}, still {None if hi is None else hi.shape[1::-1]}, mean brightness {m:.0f}"
        if m < 25 or m > 235:
            return FAIL, txt + " - too dark/bright: set camera.exposure_us in robot.yaml (tools/calibrate_hsv.py)"
        return PASS, txt + f"; images in {self.run_dir.name}/"

    def check_motors(self):
        """Each wheel alone, open loop, then closed-loop speed. ROBOT ON THE STAND!"""
        if not (self.sim or self.yes):
            if not self.ask("Is the robot ON THE STAND with both wheels OFF the ground?"):
                return SKIP, "put the robot on a stand first"
        if self.tel().estop:
            return FAIL, "e-stop pressed: release it"
        io = self.io
        io.heartbeat_enabled = False
        notes, ok = [], True
        try:
            for side, cmd in (("left", "D 0.35 0"), ("right", "D 0 0.35")):
                t0 = self.tel()
                hold(io, cmd, 1.0)
                hold(io, "D 0 0", 0.3)
                t1 = self.tel()
                dl, dr = t1.enc_l - t0.enc_l, t1.enc_r - t0.enc_r
                mine, other = (dl, dr) if side == "left" else (dr, dl)
                self.say(f"{side}: own encoder {mine:+d} counts, other {other:+d}")
                fwd = self.ask(f"Did the {side.upper()} wheel turn FORWARD (top of the wheel moving to the front)?")
                if fwd is False:
                    ok = False
                    notes.append(f"{side} motor turns backwards: swap its two motor wires (OUT1/OUT2)")
                elif mine < -200:
                    ok = False
                    notes.append(f"{side} encoder counts backwards: swap its A and B wires")
                elif abs(mine) < 200:
                    ok = False
                    notes.append(f"{side}: almost no counts ({mine}): encoder power (5 V), A/B wires, dividers; "
                                 "or the motor did not turn (driver EN/PH wires, nSLEEP GP4, VMOT)")
                if abs(other) > 100:
                    ok = False
                    notes.append(f"{side} command moved the OTHER encoder: left/right swapped (motor or encoder)")
            io.heartbeat_enabled = True
            if ok:   # closed loop: needs both motors and encoders right
                for v, w, el, er in ((200, 0, 200, 200), (0, 90, -165, 165)):
                    t_end = io.now() + 1.5
                    while io.now() < t_end:
                        io.drive(v, w)
                        io.sleep(0.04)
                    t = self.tel()
                    good = abs(t.v_l - el) < 0.15 * abs(el) + 10 and abs(t.v_r - er) < 0.15 * abs(er) + 10
                    self.say(f"V {v} {w}: wheels {t.v_l:+.0f} / {t.v_r:+.0f} mm/s (want {el:+d} / {er:+d})")
                    if not good:
                        ok = False
                        notes.append(f"speed control off for 'V {v} {w}': tune kff/kp/ki (docs/07 'Tuning')")
                io.stop()
        finally:
            io.heartbeat_enabled = True
            io.stop()
        return (PASS, "both wheels: direction, encoders and speed control ok") if ok else (FAIL, "; ".join(notes))

    def check_watchdog(self):
        """Stop talking to the Pico while the wheels turn: it must stop them within 0.25 s by itself."""
        if self.sim:
            return SKIP, "the simulator has no Pico watchdog"
        io = self.io
        io.heartbeat_enabled = False
        try:
            hold(io, "V 200 0", 1.0)
            time.sleep(0.6)                      # silence
            t = self.tel()
            ok = t.watchdog and abs(t.v_l) < 20 and abs(t.v_r) < 20
        finally:
            io.heartbeat_enabled = True
            io.stop()
        return (PASS, "Pico stopped the wheels on its own") if ok else \
            (FAIL, f"watchdog flag {t.watchdog}, wheels {t.v_l:.0f}/{t.v_r:.0f} mm/s: firmware not current?")

    def check_encoder_scale(self):
        """Turn the LEFT wheel exactly 10 times by hand: expect 22 488 counts (2248.8 per turn) +-1 %."""
        if self.sim or self.yes:
            return SKIP, "needs a person"
        want = 10 * self.cfg.robot["geometry"]["counts_per_rev"]
        res = []
        for side in ("left", "right"):
            a = self.tel()
            self.enter(f"Mark the {side.upper()} wheel, turn it exactly 10 turns FORWARD by hand, then")
            b = self.tel()
            n = (b.enc_l - a.enc_l) if side == "left" else (b.enc_r - a.enc_r)
            res.append((side, n))
            self.say(f"{side}: {n:+d} counts ({100 * (n - want) / want:+.1f} %)")
        bad = [f"{s} {n}" for s, n in res if abs(n - want) > 0.01 * want]
        return (FAIL, "off by >1 %: " + ", ".join(bad) + " -> set geometry.counts_per_rev") if bad else \
            (PASS, ", ".join(f"{s} {n}" for s, n in res))

    def check_lift(self):
        """Home the lift, move to 100 mm and back; then the box-seated switch."""
        if self.tel().estop:
            return FAIL, "e-stop pressed: release it"
        io = self.io
        io.lift_home()
        if not wait_until(io, lambda: self.tel().lift_homed, 15):
            return FAIL, ("did not home in 15 s: stepper direction (swap one coil pair or invert DIR), "
                          "home switch on GP14 to GND, TMC2209 EN on GP12")
        notes = []
        for target in (100.0, 0.0):
            io.lift_to(target, 60)
            okm = wait_until(io, lambda t=target: abs(self.tel().lift_mm - t) < 0.5 and not self.tel().lift_moving, 6)
            self.say(f"lift to {target:.0f} mm: reads {self.tel().lift_mm:.1f} mm")
            if not okm:
                notes.append(f"did not reach {target:.0f} mm")
        if not (self.sim or self.yes):
            real = input("   >> Measure the fork movement 0 -> 100 mm with a ruler next time; for now: "
                         "did the fork move up ~10 cm and back down? [y/n] ").strip().lower()
            if not real.startswith("y"):
                notes.append("movement wrong: check steps_per_mm (40 for GT2 20T at 1/8 step: MS1/MS2 pins)")
            self.say("Press the BOX-SEATED switch on the carriage (10 s)...")
            if not wait_until(io, lambda: self.tel().box_seated, 10):
                notes.append("box-seated switch not seen on GP15")
        return (PASS, "homing, moves and switch ok") if not notes else (FAIL, "; ".join(notes))


CHECKS = ["system", "components", "i2c", "power", "pico", "estop", "ui", "tof", "imu", "camera",
          "motors", "watchdog", "encoder_scale", "lift"]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", default="", help="comma-separated check names")
    ap.add_argument("--skip", default="", help="comma-separated check names to leave out")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--sim", action="store_true", help="simulator instead of the robot")
    ap.add_argument("--yes", action="store_true", help="no questions: skip the checks that need a person")
    a = ap.parse_args(argv)
    if a.list:
        for n in CHECKS:
            print(f"{n:14s} {getattr(Checker, 'check_' + n).__doc__.strip().splitlines()[0]}")
        return 0
    names = [n for n in (a.only.split(",") if a.only else CHECKS) if n and n not in a.skip.split(",")]
    for n in names:
        if n not in CHECKS:
            print(f"unknown check '{n}'; use --list")
            return 2
    run_dir = new_run_dir("hwcheck")
    setup_logging(run_dir)
    print(f"Hardware check ({'SIMULATOR' if a.sim else 'robot'}) - report: {run_dir}/report.txt\n")
    cfg, io, _, _ = open_robot(sim=a.sim, run_dir=run_dir)
    ck = Checker(io, cfg, run_dir, a.sim, a.yes)
    try:
        for n in names:
            fn = getattr(ck, "check_" + n)
            print(f"[{n}] {fn.__doc__.strip().splitlines()[0]}")
            try:
                st, txt = fn()
            except KeyboardInterrupt:
                raise
            except Exception as e:  # a crash in one check must not stop the others
                st, txt = FAIL, f"error: {e!r}"
            ck.results.append((n, st, txt))
            print(f"   => {st}: {txt}\n", flush=True)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        io.close()
    lines = [f"{n:14s} {s:4s}  {t}" for n, s, t in ck.results]
    report = "\n".join(lines)
    (run_dir / "report.txt").write_text(report + "\n")
    print("=" * 60 + "\n" + report)
    nf = sum(1 for _, s, _ in ck.results if s == FAIL)
    print(f"\n{len(ck.results)} checks: {sum(1 for _, s, _ in ck.results if s == PASS)} pass, {nf} fail, "
          f"{sum(1 for _, s, _ in ck.results if s == SKIP)} skipped")
    return 1 if nf else 0


if __name__ == "__main__":
    raise SystemExit(main())
