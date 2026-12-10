# Step 5c – Test plan for the real robot

Run the tests **in this order**. Each stage depends on the one before. Record results in a copy
of this table (date, pass/fail, numbers) and commit it: the Documentation rubric rewards
evidence of testing.

## Stage 0 – on a PC (already passing in this repo)
| ID | Test | Pass criterion |
|---|---|---|
| T-S1 | `python3 -m pytest -q` | 33/33 pass |
| T-S2 | `PYTHONPATH=src python3 tools/sim_batch.py 10` | ≥ 18/20 tasks, mean time < 170 s |

## Stage 1 – bench (robot on a stand, wheels off the ground)
| ID | Test | Procedure | Pass criterion |
|---|---|---|---|
| T-B1 | Power | Main switch on, load the CPU (`stress -c 4`) + camera preview for 10 min | `vcgencmd get_throttled` = 0x0, 5 V rail ≥ 5.0 V, CPU < 75 °C |
| T-B2 | Pico link | `mpremote` REPL; send `P` from the Pi | `A P` back; telemetry 50 Hz |
| T-B3 | Watchdog | Send `V 300 0`, then kill the Python process | Wheels stop within 0.3 s; flags bit4 set |
| T-B4 | Encoder direction/scale | Turn a wheel by hand exactly 10 turns | count ≈ +9 790 forward (±1 %), negative backward |
| T-B5 | Speed PID | `V 200 0`, `V 400 0`, `V -150 0` | Steady state within ±5 % in < 0.3 s, no oscillation |
| T-B6 | Servo calibration | Find `servo_center_us` (wheels straight) and `servo_us_per_deg` (measure ±20°) | Straight-line drift < 20 mm over 1 m (Stage 2) |
| T-B7 | Lift homing + scale | `H`, then `L 100 60`, measure | Repeatable to ±0.2 mm over 10 cycles; 100.0 ± 0.5 mm |
| T-B8 | Start button / LED / buzzer | Reboot | Two beeps, LED blinks, run starts only on button press |

## Stage 2 – motion on the floor
| ID | Test | Pass criterion |
|---|---|---|
| T-M1 | Drive 2 m straight (IMU heading hold) | Lateral error < 20 mm, distance error < 1 % |
| T-M2 | Odometry square: 1 m × 1 m loop, 5 laps | End-point error < 50 mm; heading < 3° |
| T-M3 | Minimum turning radius | Measured ≈ 208 mm (rear axle). Update `steer_max_deg` if not. |
| T-M4 | `k_turn` 90° on the floor vs. `predict_k_turn` | End-pose difference < 25 mm. Otherwise tune the sim model's speed/servo lag (`hal/sim_io.py`). |
| T-M5 | IMU drift: stand still 3 min | Yaw drift < 1° |

## Stage 3 – field (build the official field elements from the STL kit)
| ID | Test | Pass criterion |
|---|---|---|
| T-F1 | **Measure the mat** and fill in `config/field.yaml` (racks, workbench, nodes) | Every "measure" value replaced |
| T-F2 | **Aisle width vs. multi-point turn**: in each aisle, `k_turn` 90° at the slot line | No contact with the racks. If contact: reduce `leg_mm`, or approach from aisle ends. |
| T-F3 | HSV calibration at the venue light (`tools/calibrate_hsv.py`) for box, shelf, cone, item | Masks clean at 5 test positions |
| T-F4 | Box detection range/lateral accuracy at 100/200/400 mm | Range ±10 mm, lateral ±4 mm |
| T-F5 | Fork height per level: tine underside vs. shelf surface | 3.5 ± 1 mm above the surface for workbench / L1 / L2 |
| T-F6 | Single pick from L1 (robot placed by hand at the align pose) | 20/20 picks, box seated switch closes |
| T-F7 | Single pick from L2 | ≥ 18/20 |
| T-F8 | Place on the workbench | Box flat, legs fully on the bench, 20/20 |
| T-F9 | Full approach + pick from START | ≥ 9/10 |
| T-F10 | Dot cards: print the official cards, read each from the start pose 10 × | 100 % correct after the vote; < 3 s |
| T-F11 | Cone re-planning: cone at each aisle entry | Robot detects, re-plans, never touches the cone |
| T-F12 | Item classifier on the printed cube/cylinder/pyramid at 3 angles | ≥ 95 % |
| T-F13 | Vision speed: `tools/bench_vision.py` | ≥ 25 fps |

## Stage 4 – full runs
| ID | Test | Pass criterion |
|---|---|---|
| T-R1 | 20 full runs with random card/cone layouts (randomise as the Game Rules say) | Record score/time per run. Target: mean ≥ 70 % of the max score. |
| T-R2 | Battery endurance: back-to-back runs until 10.2 V | ≥ 15 runs per charge |
| T-R3 | Cold boot to READY | < 40 s |
| T-R4 | Rules check: size in a 300 × 200 × 300 box (verify the 2027 limit), weight on a scale, radios off | Pass |
