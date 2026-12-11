# Step 5c – Test plan (simulation evidence + real-robot plan)

Run the stages **in order**; each one depends on the one before. Record results in a copy of
these tables (date, pass/fail, numbers) and commit them: rubric criterion IV ("Systems
integration, testing and engineering decisions") rewards evidence.

## Stage 0 – software on a PC (done: results below)
| ID | Test | Pass criterion | Result (11 Dec 2026) |
|---|---|---|---|
| T-S1 | `python3 -m pytest -q` | all pass | **61/61 pass** |
| T-S2 | `PYTHONPATH=src python3 tools/sim_batch.py 1 20`: Mission 1 over 20 random official setups (station, blocked layout, 5 cards) | mean ≥ 70/100, 0 rule violations | **mean 89.0, min 87, max 100; 0 violations; 0 collisions** |
| T-S3 | `… sim_batch.py 2 20`: Mission 2 (station, layout, products, free units) | mean ≥ 70/100, 0 violations | **mean 98.8, min 90, max 100; 0 violations; 0 collisions** |
| T-S4 | Stress: `WRO_SIM_STRESS=2 …` (all noise sources doubled: wheel slip 2 %, track 2 %, IMU drift, ToF σ 8 mm, camera σ 3 mm / 1°, card error 4 %, product error 24 %) | no rule violation | **M1 mean 78.5, M2 mean 95.2; 0 violations; 0.2 / 0.7 minor collisions per run** |

Scores exclude the Surprise Rule (+50 per mission). The simulator applies the official scoring
tables (`src/wro_fe/sim_world.py`) to the final simulated state.

**What the simulator does *not* prove:** real camera images, lighting, wheel slip on the actual
mat, the stepper missing steps, or the box physics. These need Stages 1–4.

## Stage 1 – bench (robot on a stand, wheels off the ground)
Tool: **`python3 tools/hw_check.py`** runs T-B1…T-B8 in order and writes a report (`docs/07_bringup_guide.md` §2).

| ID | Test | Procedure | Pass criterion |
|---|---|---|---|
| T-B1 | Power | Main switch on; load the CPU (`stress -c 4`) and run a camera preview for 10 min | `vcgencmd get_throttled` = 0x0, 5 V rail ≥ 5.0 V, CPU < 75 °C |
| T-B2 | Pico link | send `P` from the Pi | `A P` comes back; telemetry at 50 Hz |
| T-B3 | Watchdog | Send `V 300 0`, then kill the Python process | Both wheels stop within 0.3 s; flags bit4 set |
| T-B4 | **E-stop** | Wheels spinning at `V 300 0` and the lift moving, then press the mushroom | Everything stops **at once without software**; flags bit6 set; after releasing, nothing moves until a new command arrives |
| T-B5 | Encoder direction and scale | Turn each wheel by hand exactly 10 turns forward | count ≈ +22 490 (±1 %) on both; negative backward |
| T-B6 | Wheel-speed PI | `V 300 0`, `V 0 90`, `V -150 0` | steady state within ±5 % in < 0.3 s, no oscillation; with `V 0 90` the wheels turn in opposite directions |
| T-B7 | Lift homing and scale | `H`, then `L 100 100`, measure | repeatable to ±0.2 mm over 10 cycles; 100.0 ± 0.5 mm |
| T-B8 | Start button / LED / buzzer | Reboot | two beeps, LED blinks, the run starts only on a button press |

## Stage 2 – motion on the floor
Tool: **`python3 tools/motion_test.py spin|straight|square|turns|shift|drift|step`** (T-M1…T-M6; `docs/07` §4).

| ID | Test | Pass criterion |
|---|---|---|
| T-M1 | **Track calibration**: 10 spins on the spot (`turn_to` × 40 quarter turns) | IMU and encoder heading agree within 1 %; then set `track` |
| T-M2 | Drive 2 m straight | lateral < 10 mm, distance < 1 % |
| T-M3 | Odometry square 1 m × 1 m, 5 laps | end-point error < 40 mm; heading < 2° |
| T-M4 | `turn_to` accuracy and drift | final error < 1°; the centre moves < 5 mm |
| T-M5 | `shift_sideways(12)` | 12 ± 2.5 mm, heading unchanged (same as the sim test) |
| T-M6 | IMU drift: stand still for 3 min | yaw drift < 1° |

## Stage 3 – field (official elements printed from the STL kit, official mat)
Tool: **`python3 tools/field_test.py station|cards|cones|pick|trip|products|bench|park`** (`docs/07` §6).

| ID | Test | Pass criterion |
|---|---|---|
| T-F1 | **Check `config/field.yaml` on the real mat**: rack positions, cone squares, order areas, charging pads, zones (values marked [MAT]) | every value within ±10 mm, or corrected |
| T-F2 | **Turn on the spot in each aisle at each unit with a box on the fork** | no contact; ≥ 15 mm of clearance seen from above |
| T-F3 | **Station detection**: robot in A and in C, 10 × each | 20/20 correct; y within ±10 mm |
| T-F4 | HSV calibration at the venue light (`tools/calibrate_hsv.py`): box, cone, product | clean masks at 5 positions |
| T-F5 | Box detection range and lateral accuracy at 150/300/500 mm | range ±5 mm, lateral ±2 mm, tilt ±1° |
| T-F6 | Gating: an empty unit with a box in the next row behind it | never reported as occupied; never used for re-localisation |
| T-F7 | Pick from the middle level (robot placed by hand on the travel line) | 20/20, box-seated switch closes |
| T-F8 | Place on the workbench | box completely on the bench (±10 mm across its depth), 20/20 |
| T-F9 | Pick from the workbench (Mission 2 layout) and place in a rack unit | 20/20 completely on the level |
| T-F10 | **Dot cards**: print the official PDF at 100 %, place 5 random cards, read from `read_A`/`read_C` | 100 % after the vote and plausibility check; < 4 s per group |
| T-F11 | **Blocked aisles**: both layouts, 10 × each, from `cone_look` | 20/20 correct; on a wrong or uncertain reading the robot must never enter an aisle with cones |
| T-F12 | Product classifier on the printed block/cylinder/pyramid in the official boxes, all 4 workbench positions | ≥ 95 % per look; 100 % after 3 looks |
| T-F13 | Vision speed: `tools/bench_vision.py` | ≥ 25 fps |

## Stage 4 – full runs
Tool: **`python3 tools/field_test.py mission 1|2`**, then the autostart service (`docs/07` §7).

| ID | Test | Pass criterion |
|---|---|---|
| T-R1 | 20 full runs of each mission with layouts randomised as in GaR p. 18, 22, 25 | record score and time per run; target mean ≥ 80/100 (M1), ≥ 85/100 (M2) |
| T-R2 | Battery endurance: back-to-back runs until 10.2 V | ≥ 15 runs per charge |
| T-R3 | Cold boot to READY | < 40 s |
| T-R4 | Rules check: size ≤ 500 × 500 × 500 mm, mass ≤ 6 kg (GR 5.6–5.8), one power switch, one start button, e-stop, radios off | pass |
