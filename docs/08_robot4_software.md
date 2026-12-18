# Robot 4 "Belt + Claw" – mission code and how to run it

Status (18 Dec 2026): **written and tested in the Python simulator only.** Nothing has run on the
real robot yet. Values marked `[GUESS]` in `config/robot4.yaml` and `config/pins_robot4.yaml` must
be checked against `ROBOT4_SPEC.md` / `build/sim/belt4.js` and the real parts.

## 1. What is where

| File | What it does |
|---|---|
| `firmware/pico_robot4/main.py` | Pico firmware (MicroPython): wheel speed PI, lift and slide position loops with home switches, timed belt moves, claw servo, 250 ms safety watchdog, e-stop sensing |
| `config/robot4.yaml` | every Robot 4 number: geometry, belt places, claw reach, speeds, camera |
| `config/pins_robot4.yaml` | every Pi and Pico pin, I²C addresses (one source of truth; a test checks the firmware agrees) |
| `src/wro_fe/robot4/hal.py` | Pi side of the hardware: Pico serial link, BNO055, VL53L0X, INA219, start button, camera |
| `src/wro_fe/robot4/planner.py` | trip planner: splits the boxes into trips of 3 and picks the cheapest order |
| `src/wro_fe/robot4/actions.py` | building blocks: pick from a rack / the bench, load the belt, bench roll-off, place on a rack |
| `src/wro_fe/robot4/missions.py` | Mission 1 and Mission 2 |
| `src/wro_fe/robot4/sim.py` | Python simulator of Robot 4 (body, belt, claw, front ToF, camera field of view) |
| `robot4_mission_1.py`, `robot4_mission_2.py` | the two programs you run |
| `tools/robot4_test.py` | bring-up and calibration, one part at a time |
| `tools/flash_pico_robot4.sh`, `deploy/wro-robot4.service` | flash the Pico, autostart at power-on |
| `tests/test_robot4.py` | 9 tests (firmware, pins, telemetry, planner, station detection, full simulated runs) |

Shared with the earlier robots (unchanged): navigation graph + A* (`planning/graph.py`), cone and
blocked-aisle detection, dot-card reading, product classification (`vision/`), odometry.

## 2. How the missions work

**Start (both missions).** Home the lift and slide, then find the start station with the one
front ToF: drive 60 mm off the wall, turn 90° left. At A the robot now faces the workbench wall
(~270 mm away); at C it faces the far wall (out of range). Nothing is typed in (GR 6.14).

**Mission 1 – Route Replanning**
1. Read the 3 order cards on the near side, look down aisles 2 and 3 for cones (only 2 layouts
   exist: aisles 2+4 or 3+1 blocked, GaR p.22), read the far cards. A duplicate or missing card
   triggers a second look.
2. Plan: the 5 units are split into a 3-box trip and a 2-box trip; every split and order is
   tried with real A* route lengths and the cheapest is kept.
3. Pick each box with the claw: camera finds the box, the robot squares up, drives 25 mm toward
   the rack, slides the claw in, grips, lifts 12 mm, pulls back. Box 1 goes onto the belt front
   and then back to the rear place, box 2 onto the front, box 3 stays in the claw. The belt
   loading runs **while the robot drives** to the next box.
4. At the bench (your roll-off method): stop with the nose 6 mm before the edge (front ToF),
   run the belt 135 mm so the front box rolls off, creep 14 mm, back off. While backing off the
   belt box moves back and the claw puts its box on the front. Each box goes to the free bench
   place nearest to the robot.
5. Park on the nearest charging pad.

**Mission 2 – Product Classification**
1. Classify the 4 products from 60 mm behind the lane (all 4 inside the 66° camera view). Three
   of one kind or an unread box triggers a second look (there are 2 of each, GaR p.25).
2. Find the blocked aisles, then plan 3 + 1 boxes. Unloading is last-in-first-out (claw box,
   then front, then rear), so the planner chooses the load order to match the rack route.
3. Pick from the bench with the claw reaching over the bench edge (the camera first checks the
   box from the lane to fix the robot's x).
4. At each row, the camera checks a unit is free (a box seen there also corrects the robot's
   position), the claw takes the box from the belt if needed, and puts it on the middle level.
5. Park.

Time is checked before every trip and every box so the robot always keeps enough time to park.

## 3. Run it on the Raspberry Pi 5

One-time setup (same as before, from the repo folder on the Pi):
```bash
sudo bash deploy/setup_pi.sh                       # apt packages, venv, UART, I2C, autostart
.venv/bin/pip install -r requirements.txt          # adds the BNO055 and VL53L0X libraries
sudo sed -i 's/i2c_arm_baudrate=400000/i2c_arm_baudrate=100000/' /boot/firmware/config.txt   # BNO055 needs 100 kHz
sudo reboot
bash tools/flash_pico_robot4.sh                    # Pico with MicroPython connected by USB
```

Use the Robot 4 program at power-on instead of the forklift one:
```bash
REPO=$(pwd)
sed "s#@REPO@#$REPO#g; s#@USER@#$USER#g" deploy/wro-robot4.service | sudo tee /etc/systemd/system/wro-robot4.service
sudo systemctl disable --now wro-robot
sudo systemctl enable --now wro-robot4
```

Bring-up, one part at a time (stop the service first: `sudo systemctl stop wro-robot4`):
```bash
.venv/bin/python tools/robot4_test.py status        # Pico alive? IMU, ToF, battery, camera ok?
.venv/bin/python tools/robot4_test.py open lift 0.4 # 1 s open-loop: lift goes UP? (else swap motor wires)
.venv/bin/python tools/robot4_test.py home          # lift down + slide back to their switches
.venv/bin/python tools/robot4_test.py lift 225      # measure the claw height with a ruler
.venv/bin/python tools/robot4_test.py slide 110
.venv/bin/python tools/robot4_test.py jaws close    # then: servo 100, servo 110 ... to find the grip angle
.venv/bin/python tools/robot4_test.py belt 135      # did a box move 135 mm?
.venv/bin/python tools/robot4_test.py drive 1000    # did the robot drive 1000 mm?
.venv/bin/python tools/robot4_test.py spin 10       # track width calibration
.venv/bin/python tools/robot4_test.py station       # robot on station A or C
```
Every tool also runs on a laptop with `--sim`.

Full runs:
```bash
.venv/bin/python robot4_mission_1.py      # waits for the start button
.venv/bin/python robot4_mission_2.py
.venv/bin/python robot4_mission_1.py --no-wait   # starts at once (testing)
```
Logs and camera images of every run go to `/home/pi/runs/<date_time>/` (`run.log`, `events.jsonl`).

Competition: `sudo bash deploy/competition_mode.sh on 1` (or `2`) selects the mission and turns
the radios off; it restarts `wro-robot`, so for Robot 4 run `sudo systemctl restart wro-robot4`
after it. Power on, wait for the LED to blink, press start.

On any PC (no robot):
```bash
pip install -r requirements.txt opencv-python-headless
python3 -m pytest -q                                 # 78 tests
python3 robot4_mission_1.py --sim --no-wait --seed 3
python3 robot4_mission_2.py --sim --no-wait --seed 3 --no-noise
```

## 4. Serial protocol (Pi ↔ Pico, 921600 baud)

Pi → Pico: `V v w` (drive + heartbeat ≥ 20 Hz), `L carriage_mm speed`, `S slide_mm speed`,
`B belt_mm speed`, `G servo_deg`, `H` (home lift + slide), `X` (stop all), `C name value`,
`D dl dr` / `M lift|slide|belt duty` (bring-up only), `P`, `I`.
Pico → Pi at 50 Hz: `T ms enc_l enc_r v_l v_r lift_mm slide_mm belt_left servo flags`.
Full description at the top of `firmware/pico_robot4/main.py`.

## 5. Wiring proposal (from `config/pins_robot4.yaml`)

Pico: GP0/1 UART to the Pi · GP2/3 left DRV8871 · GP4/5 right DRV8871 · GP6/7, GP8/9 wheel
encoders · GP10/11 lift DRV8871 · GP12/13 lift encoder · GP14 lift home switch · GP15 slide home
switch · GP16 PWMA (belt), GP17 PWMB (slide), GP18/19 AIN1/2, GP20/21 BIN1/2 on the TB6612FNG
(STBY to 3.3 V) · GP22 MG90S · GP26/27 slide encoder · GP28 motor-supply sense after the e-stop.
That uses every free Pico pin. Pi: GPIO5 start button, GPIO6 button LED, GPIO26 Pico RUN,
I²C-1 for BNO055 (0x28), INA219 (0x40), VL53L0X (0x29).

Parts this needs that are not in the notes: **2 limit switches** (lift bottom, slide rear) and an
**N20 with encoder** for the slide. The belt N20 can be without an encoder (timed moves).

## 6. Simulator results (30 random setups each, nominal noise)

| | Mission 1 | Mission 2 |
|---|---|---|
| mean score (of 100) | **99.4** (28 of 30 runs = 100, min 86) | **95.0** (16 of 30 = 100, min 85) |
| mean time / slowest | 139 s / 149 s | 143 s / 158 s |
| rule violations (cone, blocked aisle) | 0 | 0 |
| rack touches while turning in aisles | 3.9 per run | 6.2 per run |

Mission 2 loses points when the simulated camera misreads a product (it is set to misread 12 %
of the time on purpose) or a box lands 10-15 mm off the row centre (x error, see §7.2).
Times are longer than the 92 s / 87 s of the web simulator because the lift (60 mm/s), slide
(150 mm/s) and belt (120 mm/s) speeds here are guesses; set the measured ones in `robot4.yaml`.
Reproduce: `python3 robot4_mission_1.py --sim --no-wait --seed N` for N = 1..30.

## 7. Known problems and assumptions

1. **The corners clear the racks by only 2 mm when turning in an aisle** (198 mm radius, 200 mm
   half-aisle). The Python simulator counts a touch whenever the robot turns more than 2 mm off
   the centre line, and that happens on many turns (odometry is never that exact). The code
   centres the robot as well as it can (box vision, front ToF down the aisle, centring before
   turns), but a real robot will rub the racks unless (a) the chassis corners are low enough to
   pass under the rack's bottom shelf, or (b) the corners are cut to ≤ 185 mm radius.
2. Robot 4 has no side sensors, so its x position in an aisle comes from odometry plus the
   camera seeing a box. In Mission 2 an empty unit gives no fix.
3. No sensor tells the claw it really holds a box; the camera checks the box left the shelf.
4. `[GUESS]` values: gear ratios, lead screw lead, belt speed, servo angles, nose/claw positions,
   camera position. Calibrate each with `tools/robot4_test.py`.
5. The battery and its mounting are still open; `min_battery_v` assumes a 12 V pack.
