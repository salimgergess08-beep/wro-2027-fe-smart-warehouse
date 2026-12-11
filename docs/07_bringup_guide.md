# Step 8 – Bring-up guide: from "robot built" to "full run on the map"

This guide is the order of work after the robot is assembled. Each step uses one tool from
`tools/`, and each step must pass before you start the next one. Every tool also runs on a laptop
with `--sim`, so you can learn how it works before the robot exists.

> **Honest status:** all of this code is tested in the simulator and against fake drivers
> (`tests/test_hardware_layer.py`). None of it has run on real hardware yet. Expect to fix wiring
> mistakes and to tune a few numbers. The tools are built to show you *which* number to change.

| Step | What | Tool | Time |
|---|---|---|---|
| 0 | Wire it (checklist below) | multimeter | 2–3 h |
| 1 | Flash the Pi and the Pico | `deploy/setup_pi.sh`, `tools/flash_pico.sh` | 45 min |
| 2 | Bench check, wheels off the ground | `tools/hw_check.py` | 15 min |
| 3 | Drive it by hand | `tools/teleop.py` | 10 min |
| 4 | Calibrate the motion on the floor | `tools/motion_test.py` | 1 h |
| 5 | Calibrate the colours on the mat | `tools/calibrate_hsv.py` | 30 min |
| 6 | Test each mission part on the map | `tools/field_test.py` | 2–3 h |
| 7 | Full runs, then competition mode | `field_test.py mission`, `deploy/competition_mode.sh` | ongoing |

All pins live in **`config/pins.yaml`**. If you must move a wire, change it there and in the
`PIN_*` lines of `firmware/pico/main.py`, then run `pytest`. `tests/test_hardware_layer.py` fails if
the two files disagree.

---

## 0. Wiring checklist

Tick each line with the power **off**, then check it with a multimeter (continuity) before the
first power-on. "Pin" is the physical pin number on the header, not the GPIO number.

### 0.1 Power (do this first, without the Pi and the Pico plugged in)
- [ ] Battery → 7.5 A fuse → main switch → VBAT. Measure 11–12.6 V after the switch.
- [ ] VBAT → INA219 VIN+ ; INA219 VIN− → D36V50F5 input (the shunt is on the high side).
- [ ] D36V50F5 output: **measure 5.0–5.2 V with nothing connected**, then connect it.
- [ ] VBAT → e-stop (NC) → VMOT → DRV8874 left VM, DRV8874 right VM, TMC2209 VM.
      Press the e-stop: VMOT must read 0 V.
- [ ] VMOT → 47 k → node → 10 k → GND; node → Pico GP28 (pin 34). At 12.6 V the node is 2.2 V.
- [ ] One star ground: battery −, regulator GND, both DRV8874, TMC2209, Pi, Pico, sensors.

### 0.2 Raspberry Pi 5 (40-pin header)
| Pin | GPIO | Wire to | Check |
|---|---|---|---|
| 2, 4 | 5 V | regulator 5 V (18 AWG, short) | ☐ |
| 6, 9 | GND | star ground | ☐ |
| 1 | 3V3 | VIN of BNO085, INA219, 3 × VL53L1X | ☐ |
| 3 | GPIO2 SDA | SDA of all five I²C boards | ☐ |
| 5 | GPIO3 SCL | SCL of all five I²C boards | ☐ |
| 8 | GPIO14 TX | Pico **GP1** (pin 2) – crossed! | ☐ |
| 10 | GPIO15 RX | Pico **GP0** (pin 1) – crossed! | ☐ |
| 11 | GPIO17 | VL53L1X **front** XSHUT | ☐ |
| 13 | GPIO27 | VL53L1X **left** XSHUT | ☐ |
| 15 | GPIO22 | VL53L1X **right** XSHUT | ☐ |
| 18 | GPIO24 | BNO085 INT | ☐ |
| 22 | GPIO25 | BNO085 RST | ☐ |
| 29 | GPIO5 | start button → GND | ☐ |
| 31 | GPIO6 | 220 Ω → start-button LED + ; LED − → GND | ☐ |
| 33 | GPIO13 | buzzer + ; buzzer − → GND (passive piezo, PWM tone) | ☐ |
| 37 | GPIO26 | Pico **RUN** (pin 30) | ☐ |
| CAM/DISP 0 | – | Camera Module 3 Wide, 500 mm cable | ☐ |

### 0.3 Raspberry Pi Pico 2
| Pin | GP | Wire to | Check |
|---|---|---|---|
| 1 / 2 | GP0 / GP1 | Pi pin 10 / Pi pin 8 (UART crossed) | ☐ |
| 4 / 5 | GP2 / GP3 | left DRV8874 EN / PH | ☐ |
| 17 / 21 | GP13 / GP16 | right DRV8874 EN / PH | ☐ |
| 6 | GP4 | nSLEEP of both DRV8874 | ☐ |
| 7 | GP5 | nFAULT of both DRV8874 (wired together) | ☐ |
| 9 / 10 | GP6 / GP7 | left encoder A / B **through 10k/20k dividers** | ☐ |
| 11 / 12 | GP8 / GP9 | right encoder A / B **through 10k/20k dividers** | ☐ |
| 14 / 15 / 16 | GP10 / GP11 / GP12 | TMC2209 STEP / DIR / EN | ☐ |
| 19 | GP14 | lift home switch → GND | ☐ |
| 20 | GP15 | box-seated switch → GND | ☐ |
| 31 / 32 | GP26 / GP27 | left / right DRV8874 IPROPI | ☐ |
| 34 | GP28 | VMOT divider node | ☐ |
| 39 | VSYS | 5 V through a 1N5819 Schottky diode (stripe toward the Pico) | ☐ |
| 3, 8, 13… | GND | star ground | ☐ |

**Encoder dividers:** each encoder output → 10 k → Pico pin, and Pico pin → 20 k → GND. The encoders
get **5 V** (they need 3.5 V or more), so their 5 V output becomes 3.3 V at the Pico. Never connect
a 5 V signal straight to a Pico or Pi pin.

**DRV8874 carriers:** PMODE → GND (PH/EN mode). Each IPROPI already has its resistor on the carrier.
**TMC2209:** MS1/MS2 set to 1/8 step, the current potentiometer at about 1.0 A (Vref ≈ 1.4 V on the
BIGTREETECH V1.3, check its sheet), VIO = 3.3 V from the Pico 3V3 (pin 36).

---

## 1. Software on the Pi and the Pico

1. Flash **Raspberry Pi OS 64-bit** on the microSD (`05_pi_setup.md` §1), then boot and connect
   to Wi-Fi.
2. Get the code and run the setup script once:
   ```bash
   git clone https://github.com/salimgergess08-beep/wro-2027-fe-smart-warehouse.git
   cd wro-2027-fe-smart-warehouse
   sudo bash deploy/setup_pi.sh
   sudo reboot
   ```
   The script turns on I²C at 400 kHz and UART0, switches off the serial console, makes a `.venv`
   and installs the `wro-robot` service. That service starts the mission program at boot.
3. **For all the tests below, stop the service** so that it does not fight your tools:
   ```bash
   sudo systemctl stop wro-robot
   source .venv/bin/activate
   ```
4. Flash the Pico. The first time only, install MicroPython: hold BOOTSEL, plug the Pico into the
   Pi's USB port and copy the RP2350 UF2 onto the drive that appears. Then:
   ```bash
   bash tools/flash_pico.sh
   ```
   The Pico LED blinks at 1 Hz. You can leave the USB cable in; the robot talks to the Pico over
   the UART.

---

## 2. Bench check (robot on a box, wheels in the air)

```bash
python3 tools/hw_check.py            # all checks, it asks you to do things (press the e-stop, turn a wheel…)
python3 tools/hw_check.py --list     # names of the checks
python3 tools/hw_check.py --only tof,imu
```

It runs these checks in order: system (throttling, temperature), components, I²C scan, power, Pico
link, e-stop, start button / LED / buzzer, ToF (you cover each sensor with your hand), IMU (drift
and turn sign), camera, motors (open loop then closed loop), watchdog, encoder scale, and lift. Each
line ends in **PASS / FAIL / SKIP** with the reason and what to look at. The report is saved in
`runs/<time>_hwcheck/report.txt`. **Fix every FAIL before going on.**

| Symptom | Look at |
|---|---|
| Pico check fails: no telemetry | TX/RX not crossed; firmware not flashed; `dtparam=uart0=on` missing; serial console still on |
| ToF `left` answers when you cover the **right** sensor | XSHUT wires 13 and 15 swapped (or swap them in `pins.yaml`) |
| a ToF never appears / `0x29` left over in the scan | that XSHUT wire is loose; that board then keeps the default address |
| a wheel turns backwards on a forward command | swap the two motor wires of that wheel (not the encoder) |
| an encoder counts down while its wheel goes forward | swap encoder A and B of that wheel |
| IMU turn sign wrong (a left turn reads negative) | the BNO085 is mounted upside down: mount it chip side up, flat |
| BNO085 errors at random | lower the I²C speed: `dtparam=i2c_arm_baudrate=100000` in `/boot/firmware/config.txt` (the Pi ignores the speed asked for in code) |
| the e-stop check never sees the flag | the GP28 divider is not on VMOT *after* the e-stop |

---

## 3. Drive it by hand

```bash
python3 tools/teleop.py
```
`h` homes the lift. `w a s d` drive, `space` stops, `+ -` change the speed, `1 2 3` move the fork
to the workbench / travel / shelf height, `p` saves a picture. The screen shows the battery, the ToF
distances, the heading and the position from odometry. If you stop pressing keys the robot stops
by itself (the heartbeat sends a stop after 0.3 s, and the Pico stops after 250 ms without a
command).

---

## 4. Calibrate the motion (on the mat or a flat floor)

Run these in order. Each test prints the number to change and the file it goes in.

```bash
python3 tools/motion_test.py spin --turns 10   # IMU vs. encoders -> track (robot.yaml + firmware)
python3 tools/motion_test.py straight --mm 2000 # measure the real distance with a tape -> counts_per_rev
python3 tools/motion_test.py turns             # turn_to accuracy, each error < 1 deg
python3 tools/motion_test.py square --laps 3   # odometry: end error < 40 mm
python3 tools/motion_test.py shift             # the 12 mm side step the picks use
python3 tools/motion_test.py drift --s 180     # IMU drift standing still, < 1 deg
python3 tools/motion_test.py step --v 300      # wheel speed step; CSV in runs/
```

After changing `track` or `counts_per_rev` in `config/robot.yaml`, also change `track_mm` /
`mm_per_count` in `P = {…}` in `firmware/pico/main.py` and run `tools/flash_pico.sh` again.

### Tuning the wheel PI (only if `step` looks bad)
Look at `runs/<time>_motion_step/step_response.csv` (columns: time, target, left, right).
1. **Feed-forward first:** `kff` = duty / speed. If the speed settles too low with no overshoot,
   raise `kff` by 10 %.
2. **Overshoot > 10 % or ringing:** lower `kp` by 30 %.
3. **Slow to reach the target (rise > 0.3 s):** raise `kp` by 30 %.
4. **Never quite reaches it:** raise `ki`.

You can try values without reflashing: `C kp 0.0020` sets one until the next reset (in `teleop`
there is no prompt for it, so use a Python shell with `io.send("C kp 0.0020")`). Write the values
you keep into `firmware/pico/main.py`.

---

## 5. Colours at your light

```bash
python3 tools/calibrate_hsv.py box_green
python3 tools/calibrate_hsv.py cone_orange
python3 tools/calibrate_hsv.py item_white        # also shelf_red, dot_dark (config/vision.yaml)
python3 tools/bench_vision.py                     # >= 25 fps
```
Needs a screen on the Pi (HDMI or VNC). Move the sliders until only the target is white, then press
`s`. Do it again at the venue during practice time.

---

## 6. Mission parts on the map, one by one

Place the robot on start pad A or C as in a real run. Every command saves a log in `runs/`.

```bash
python3 tools/field_test.py station           # which start pad am I on? (T-F3)
python3 tools/field_test.py startup           # leave the pad, read cards + cones
python3 tools/field_test.py cards             # the 5 dot cards (T-F10)
python3 tools/field_test.py cones             # blocked aisles 2+4 or 3+1 (T-F11)
python3 tools/field_test.py pick U5 --blocked 31          # drive to unit 5 and pick the box (T-F7)
python3 tools/field_test.py trip U5 --wb 2 --blocked 31   # unit 5 -> workbench place 2 (T-F8)
python3 tools/field_test.py products          # Mission 2: classify the 4 workbench products (T-F12)
python3 tools/field_test.py bench P1 U7 --blocked 24      # Mission 2: workbench -> rack (T-F9)
python3 tools/field_test.py park
```
`--blocked 24|31` skips the cone reading so you can test one thing at a time. Try any command with
`--sim --seed 3` on a laptop first to see what it should print.

If the robot is off by a constant amount at the racks or the workbench, measure the real mat and
correct `config/field.yaml` (the values marked `[MAT]`, test T-F1) before changing any code.

---

## 7. Full runs, then competition

The two competition programs are at the top of the repository:

| File | Mission |
|---|---|
| **`code_mission_1.py`** | CODE MISSION 1 – Route Replanning |
| **`code_mission_2.py`** | CODE MISSION 2 – Product Classification |

```bash
python3 code_mission_1.py           # waits for the start button, then the full 2 min run
python3 code_mission_2.py
python3 code_mission_1.py --no-wait # start at once (testing)
python3 tools/field_test.py mission 1   # the same run with the event printout of the field tests
```
Record the score with `tools/score_calc.py` and the run log for every attempt (Stage 4 of
`05_test_plan.md`). When the runs are reliable:

```bash
sudo systemctl start wro-robot                # the real start-up path: wait for the start button
sudo bash deploy/competition_mode.sh on 1     # radios off, CODE MISSION 1 runs at power-on (2 = CODE MISSION 2)
sudo bash deploy/competition_mode.sh off      # back to development
```

---

## 8. Other faults

| Symptom | Cause / fix |
|---|---|
| The Pi reboots when the motors start | the 5 V wire is too thin or too long; `vcgencmd get_throttled` ≠ 0x0 |
| `Permission denied: /dev/ttyAMA0` | log out and back in after `setup_pi.sh` (group `dialout`) |
| The robot jerks and stops every 0.25 s | the Pico watchdog trips: another program holds the UART, or the service is still running |
| The lift does not home | home switch wiring (GP14 to GND when pressed); TMC2209 EN is low = on |
| The wheels creep after a stop | `kff` too high or the integrator: re-run `motion_test step` |
| A ToF reads `None` | its reading is older than 0.25 s: that sensor or the I²C bus has stalled; see `hw_check --only i2c,tof` |
