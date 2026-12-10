# Step 5a – Software: architecture and missions

```
 Raspberry Pi 5 (Python 3, Raspberry Pi OS 64-bit)                    Pico 2 (MicroPython)
 ┌──────────────────────────────────────────────────────────┐  UART   ┌──────────────────────┐
 │ main.py ─ waits for start button, runs mission sequence  │ 921600  │ firmware/pico/main.py │
 │  missions/  read_cards · serve_tasks · park · …          │ ──────► │  V speed steer        │
 │  missions/primitives.py  navigate · approach · pick/place│ ◄────── │  T telemetry 50 Hz    │
 │  planning/graph.py   A* on field graph, cone blocking    │         │  PID 200 Hz, encoder  │
 │  control/motion.py   Stanley line tracking, k-turns      │         │  IRQs, servo PWM,     │
 │  control/odometry.py encoder + BNO085 yaw, re-localise   │         │  PIO stepper, 250 ms  │
 │  perception.py ─ vision/ (OpenCV): dot_cards, boxes,     │         │  safety watchdog      │
 │                   cones, items       ◄── picamera2       │         └──────────────────────┘
 │  hal/ pi_io (real) │ sim_io (simulator, same interface)  │
 └──────────────────────────────────────────────────────────┘
```

**Same code, two back-ends.** Missions talk only to `RobotIO` (`hal/base.py`) and `Perception`.
`hal/sim_io.py` implements both on a kinematic model: bicycle model, servo slew, speed lag, IMU
drift, wheel slip and collision checks. Every mission can therefore run on a laptop:

```bash
PYTHONPATH=src python3 -m wro_fe.main --sim --no-wait          # one simulated match
PYTHONPATH=src python3 tools/sim_batch.py 10                    # 10 noisy runs + statistics
python3 -m pytest -q                                            # 33 unit tests
```

## Missions (`src/wro_fe/missions/standard.py`)

Official 2027 missions aren't known (see Step 1). The missions are built from hypotheses H1–H5 and
the sequence is configured in `config/mission_sequence.yaml`.

| Mission | Hypothesis | What it does | Key parameters |
|---|---|---|---|
| `home_lift` | – | Drives the fork down to the limit switch (stepper position = 0) | 8 s timeout |
| `read_cards` | H2 | 5-frame majority vote of the dot card → `config/dot_cards.yaml` table → task list. If the card can't be read or isn't in the table, uses `fallback_tasks` so the robot still scores. | `votes`, `grid`, `table` |
| `serve_tasks` | H1 | For each task, nearest first: **pick** (navigate → align → set fork height → insert 75 mm → lift 12 mm → reverse out), then **place** at the destination (workbench slot or another rack slot). Skips tasks outside the lift range (level 3) or when time is short. Retries a failed pick once. | `insert_gap`, `lift_clearance`, `INSERT_DEPTH` |
| `identify_item` | H3 | 5-frame vote of the item classifier (cube / cylinder / pyramid) | `item_white` HSV |
| `park` | H5 | Navigates to `PARK`, faces the node heading, stops. Always run at the end if time is left. | `park_reserve_s` |
| *(built-in)* cone avoidance | H4 | During every drive, cones seen within 140 mm of the path and < 700 mm ahead block that graph edge: the robot backs to the last node and re-plans with A*. | `min_cone_area_px` |

### How the precise pick works (the hard part)
1. **Model-based turn placement.** Before the multi-point turn at a slot, `Motion.predict_k_turn`
   runs the identical `k_turn` code on a noise-free copy of the vehicle model (a "digital twin").
   The turn is then started from a point chosen so that it **ends** at the align pose.
2. **Visual re-localisation.** At the slot, the camera measures the box face: range from its 80 mm
   width, lateral offset from its centroid, heading from its tilt. The odometry pose is **reset**
   from this, so drift never accumulates across tasks.
3. **Corrections.** Forward error → straight drive. Lateral error ≤ 22 mm → reverse S-shuffle.
   Larger → "sidestep" (turn, drive, turn back, with the twin-predicted compensation).
4. **Fork height** comes from the shelf heights measured off the official STL (135/225 mm), minus the
   tine offset. The stepper hits it to ±0.05 mm after homing.

### Simulation results (placeholder field layout, 10 noisy runs, `tools/sim_batch.py 10`)

| Metric | Result |
|---|---|
| Tasks served (pick + place) | **19 / 20** |
| Mean run time (2 tasks + card read + park) | **149 s** of 180 s |
| Body contacts with racks/workbench | **~10 per run.** Open issue: mostly grazing during multi-point turns in the estimated 480 mm aisles and on corner-cutting at aisle entries. **The real aisle width decides this. Measure it first** (see test plan T-F2). |

These numbers are only as good as the simulator. They show that the **logic** works end to end.
They say nothing yet about real-world success rates.

## Firmware (`firmware/pico/main.py`)
See the docstring for the full serial protocol. Safety behaviour:
* No `V` command for **250 ms** → motor off, steering centred, lift stopped (`flags bit4`).
* Hardware watchdog **1 s** → Pico reboots with all outputs off.
* The Pi's `PiIO` heartbeat thread re-sends the last drive command at 25 Hz, so a slow vision
  frame doesn't trip the watchdog. A crashed Python process does.

## Configuration files (`config/`)
| File | Content |
|---|---|
| robot.yaml | geometry, lift calibration, speeds, camera exposure, safety limits |
| field.yaml | **placeholder** field layout: racks, workbench, navigation graph. **Measure the real mat.** |
| dot_cards.yaml | card grid + pattern→task table (**empty until the Dot Cards PDF is read**) |
| vision.yaml | HSV thresholds (calibrate with `tools/calibrate_hsv.py`) |
| mission_sequence.yaml | mission order + fallback tasks |
| scoring.yaml | point model for `tools/score_calc.py` |
