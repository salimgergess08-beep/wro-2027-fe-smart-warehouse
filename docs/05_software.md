# Step 5a – Software: architecture and missions

```
 Raspberry Pi 5 (Python 3, Raspberry Pi OS 64-bit)                     Pico 2 (MicroPython)
 ┌───────────────────────────────────────────────────────────┐ UART   ┌────────────────────────┐
 │ main.py ─ waits for the start button, runs mission 1 or 2  │ 921600 │ firmware/pico/main.py  │
 │  missions/standard.py  route_replanning · product_classif. │ ─────► │  V v_mm_s w_deg_s      │
 │  missions/primitives.py detect_station · navigate ·        │ ◄───── │  T telemetry 50 Hz     │
 │                 approach_slot · pick · place · park        │        │  2× wheel PI @ 200 Hz  │
 │  planning/graph.py   A* on the field graph, blocked aisles │        │  4× encoder IRQs       │
 │  control/motion.py   turn on the spot, line following,     │        │  PIO stepper (lift)    │
 │                      sideways shift                        │        │  250 ms cmd watchdog   │
 │  control/odometry.py diff-drive encoders + BNO085 yaw      │        │  1 s hardware WDT      │
 │  perception.py ─ vision/ (OpenCV): dot cards, boxes,       │        │  e-stop sense (GP28)   │
 │                  cones, products      ◄── picamera2        │        └────────────────────────┘
 │  hal/ pi_io (real robot) │ sim_io (simulator, same API)    │
 └───────────────────────────────────────────────────────────┘
```

**Same code, two back-ends.** Missions talk only to `RobotIO` (`hal/base.py`) and to
`Perception` (`perception.py`). `hal/sim_io.py` implements both for a simulated official field.
The simulator models:
* differential drive with speed lag, wheel slip, track-width error and IMU drift;
* ToF ray-casting;
* fork physics (pick, push, place);
* collisions of the body **and the carried box** with walls, racks and the workbench;
* the **rule violations** that end a run (touching a cone, entering a blocked aisle).

`sim_world.py` builds a random official setup (GaR p. 18, 22, 25) and scores the end state with
the official tables.

```bash
PYTHONPATH=src python3 -m wro_fe.main --sim --mission 1 --seed 3 --no-wait   # one simulated run
PYTHONPATH=src python3 tools/sim_batch.py 1 20                               # 20 random M1 setups
WRO_SIM_STRESS=2 PYTHONPATH=src python3 tools/sim_batch.py 2 20              # all noise doubled
python3 -m pytest -q                                                         # 61 tests
```

## Missions (`src/wro_fe/missions/standard.py`)
Select the mission in `config/mission_sequence.yaml` (`mission: 1|2`) or with `--mission`.

### Mission 1 – Route Replanning (GaR p. 15–19)
1. `start_up`: home the lift, drive 60 mm off the pad, raise the fork to travel height.
2. `detect_station`: the robot only knows it started on a charging pad. The **side ToF sensors**
   measure the side walls: left near and right far means station A, the opposite means C. The
   y position comes from the distance to the wall. The pose and graph are set from this.
3. `read_orders`: read the near order cards (2–3, from `read_A` or `read_C`). Each card is
   decoded from its dot pattern (`vision/dot_cards.py`) with a vote over several frames. A
   duplicate or missing unit triggers a re-read from 80 mm closer.
4. `detect_blocked`: from `cone_look` (1143, 1880, facing the racks) the camera sees the cones.
   They decide which of the two legal layouts applies ({2,4} or {3,1} blocked). The A* graph
   removes those aisles; touching a cone or entering a blocked aisle ends the run, so the
   navigator also checks for cones at every aisle mouth.
5. Read the far cards the same way.
6. Trips, order by order: pick the box from its rack unit (middle level), carry it, place it on
   the workbench slot (centre slots first).
   * Before each trip, an **adaptive time check** runs: mean measured trip time + time to park + 3 s.
   * If there is not enough time left, the robot parks instead.
7. `park` at the nearest charging station (full points when covering the pad).

### Mission 2 – Product Classification (GaR p. 20–25)
1. Start-up and station detection as in Mission 1.
2. From lane x = 1143 the camera looks into the 4 boxes on the workbench and classifies the products
   (`vision/items.py`: block / cylinder / pyramid by contour shape).
   * A type seen 3 or more times triggers a re-check.
   * Each box gets a close-up second look before it is picked.
3. Find the blocked aisles (as above).
4. For each box:
   * pick it from the bench;
   * check that the target unit is free (`unit_occupied`, 2 of 3 looks);
   * place it on a free unit of the right row: block → row 1, cylinder → row 2, pyramid → row 3;
   * if that row has no free unit, any free unit (partial points are better than none).
5. Park.

### How a precise pick works (`approach_slot`, `_slot_error`)
1. **Navigate** on the graph to the slot's node on the aisle travel line, merging collinear legs
   so the robot does not stop at every node.
2. **Square up** (turn on the spot to the approach heading), *then* measure. The camera measures
   the box face: range from its width, lateral offset from its centroid, heading from its tilt.
   * Readings outside the expected range ±90 mm or more than 70 mm sideways are discarded; this
     stops a box in the next row, seen through an empty unit, being used.
   * The remaining readings are averaged; the pose is re-localised from them (heading blended 50/50).
3. **Correct:** forward error → drive; lateral error → `shift_sideways` (turn 90°, drive, turn
   back). Tolerances depend on the mode: lateral 3 mm when picking, 8 mm when placing; forward
   4 mm, or 8 mm when placing in a rack.
4. **Fork:** tine underside 3.5 mm above the shelf, insert 95 mm, lift 12 mm, back out. The 30 mm
   tine in the 55 mm tunnel gives ±12.5 mm tolerance. Place is the same in reverse; the box-seated
   switch confirms both.

## Simulation results (official field and scoring, 20 random setups each)
| Run | Mission 1 (/100) | Mission 2 (/100) | Rule violations | Collisions per run |
|---|---|---|---|---|
| nominal noise | **mean 89.0** (87–100) | **mean 98.8** (90–100) | 0 | 0 |
| `WRO_SIM_STRESS=2` | mean 78.5 (min 60) | mean 95.2 | 0 | 0.2 / 0.7 (grazes) |

Surprise Rule points (+50 per mission) are not included. Mission 1 points are mostly lost to the
time limit when orders are far apart (the robot then parks instead of starting a trip it cannot
finish).

**These numbers show the logic works end to end on the official geometry. They are not
real-world success rates**; see `docs/05_test_plan.md` stages 1–4.

## Bugs the simulator found (kept as engineering-process evidence)
| Symptom | Cause | Fix |
|---|---|---|
| Heading off by 180° at station C | `detect_station` overwrote the odometry start heading | removed that line; test `test_station_detection_by_side_tof[C]` |
| Robot drifted away from the line in reverse | wrong steering sign in reverse | same sign forward and reverse |
| 40 mm tine pushed boxes instead of entering | measured before squaring up; ±7.5 mm too tight | square up, then measure; tine 30 mm |
| Drove through a rack into a blocked aisle | a row-2 box seen through an empty unit was used for re-localisation | range gating, averaging, heading blending |
| Carried box hit the rack on turns | box corner at 194 mm radius with an 80 mm insert | insert 95 mm; `r_max` = 180 checked by a test |
| Missed parking at 180 s | fixed 30 s trip estimate | adaptive time check |

## Firmware (`firmware/pico/main.py`)
See the docstring for the full serial protocol: `V v w`, `L pos speed`, `H`, `P`, telemetry
`T ms encL encR vL vR lift flags mAL mAR`. Safety:
* No `V` command for **250 ms** → both motors off, lift stopped (`flags` bit 4).
* **E-stop** cuts VMOT in hardware. The Pico senses it on GP28 (`flags` bit 6), and the Pi
  aborts the mission.
* Hardware watchdog **1 s** → the Pico reboots with all outputs off.
* `PiIO` re-sends the last drive command at 25 Hz, so a slow vision frame does not trip the
  watchdog. A crashed Python process does.

## Configuration files (`config/`)
| File | Content |
|---|---|
| robot.yaml | geometry (track, wheels, r_max), lift calibration, speeds, camera, safety limits |
| field.yaml | **official** layout from the Game Rules and mat PDF: racks, aisles, workbench, order areas, stations, cone squares, poses. Values marked [MAT] are to be checked on the printed mat (T-F1). |
| dot_cards.yaml | the 9 official dot patterns (unit = number of dots) |
| vision.yaml | HSV thresholds (calibrate with `tools/calibrate_hsv.py`) |
| mission_sequence.yaml | `mission: 1` or `2` |
| scoring.yaml | official points, used by `tools/score_calc.py` and the simulator scorer |
