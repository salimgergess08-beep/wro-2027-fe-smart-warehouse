# WRO 2027 Future Engineers – Smart Warehouse · Raspberry Pi 5 differential-drive forklift

An autonomous **forklift robot** for the WRO 2027 Future Engineers "Smart Warehouse" challenge,
**Advanced age group (18–23)**.
* A Raspberry Pi 5 (8 GB) with Camera Module 3 Wide, OpenCV and picamera2 handles vision,
  planning and the missions.
* A Raspberry Pi Pico 2 handles the real-time wheel control, the lift stepper and the safety
  watchdogs.
* Parts cost: **$630 of $700**.

### 📘 [Engineering Documentation (organised by the official 2027 rubric)](docs/06_engineering_documentation.md)
### 🧭 [New here? Reading order for this repository](READING_ORDER.md)

![CAD render](cad/assembly_preview.png)

> **Status (11 Dec 2026): designed, coded and simulated, not built yet.**
> Every rule used comes from the **official 2027 PDFs** (in `docs/official/`, cited by page).
> Every result in this repository comes from **simulation or calculation**. The robot has not
> been built or run on a real mat.

## 🤖 Robot 4 "Belt + Claw" (our chosen robot)
Mission code for Robot 4 (Pi 5 + Pico, belt + claw, 3 boxes per trip) lives next to the forklift
code: **[`docs/08_robot4_software.md`](docs/08_robot4_software.md)** explains how it works and how
to run it. Programs: `robot4_mission_1.py`, `robot4_mission_2.py` (add `--sim --no-wait` on a PC);
firmware `firmware/pico_robot4/main.py`; settings `config/robot4.yaml`, `config/pins_robot4.yaml`.
Simulation only so far (30 setups: Mission 1 ≈ 99 / 100, Mission 2 ≈ 95 / 100).

## Robot overview
| Subsystem | What | Code / files |
|---|---|---|
| Drive | 2× Pololu 25D 47:1 HP encoder gearmotors, 70 mm wheels, 210 mm track, 2 ball casters. Turns **on the spot**; every point (a carried box included) is within **180 mm** of the turning centre, to fit the 400 mm aisles. | `firmware/pico/main.py` (wheel PI 200 Hz), `src/wro_fe/control/` |
| Fork / lift | single 30 × 3 mm aluminium tine in the box's 55 × 10 mm tunnel; NEMA17 stepper + GT2 belt + MGN9 rail, 200 mm travel | firmware `Lift` (PIO), `missions/primitives.py` (`pick`, `place`) |
| Vision | Camera Module 3 Wide on a 400 mm mast, 45° down: dot cards, cones, box faces, products | `src/wro_fe/vision/`, `perception.py` |
| Other sensors | BNO085 IMU, 3× VL53L1X ToF (station detection, walls, workbench), INA219, box-seated switch | `hal/pi_io.py` |
| Safety | latching e-stop on motor power, Pico 250 ms command watchdog + 1 s hardware WDT | firmware, `docs/04` §3 |
| Brain | A* route planning around the blocked aisles, visual re-localisation at every box, Missions 1 and 2 | `planning/`, `missions/` |

## Repository map
```
code_mission_1.py           CODE MISSION 1 – Route Replanning: run this on the robot (or with --sim)
code_mission_2.py           CODE MISSION 2 – Product Classification
docs/
  official/                   official 2027 PDFs + text extracts (General Rules, Game Rules, Mat, Dot Cards, Rubric)
  01_rules_summary.md         Step 1 – rules summary with page numbers
  02_game_mat_analysis.md     Step 2 – field coordinates, access, dot-card logic
  03_strategy.md              Step 3 – 3 strategies compared, chosen B, expected score
  04_robot_design.md          Step 4 – concept, BOM, wiring + GPIO, power, printed parts
  bom.csv                     parts list with links and prices (tools/bom_total.py)
  05_software.md              Step 5 – architecture, missions, simulation results
  05_test_plan.md             Step 5 – test stages 0–4 with pass criteria
  05_pi_setup.md              Step 5 – OS, libraries, autostart, competition mode
  06_engineering_documentation.md   Step 6 – THE engineering documentation (rubric I–V)
  07_bringup_guide.md         after the build: wiring checklist, flashing, calibration, field tests
cad/        forklift.scad (parametric OpenSCAD), stl/ (printable parts), assembly renders
firmware/   pico/main.py  (MicroPython for the Pico 2)
src/wro_fe/ Pi software:
  main.py              entry point (start button → mission 1 or 2 → park)
  missions/            standard.py (M1, M2), primitives.py (navigate, approach, pick, place, park)
  planning/graph.py    field graph + A*
  control/             odometry.py (encoders + IMU), motion.py (turns, line following, shifts)
  vision/              dot_cards, cones, boxes, items (products)
  hal/                 base.py (interface), pi_io.py (real robot), pico_link.py (UART), sim_io.py (simulator)
  sim_world.py         random official setups + official scorer
config/     pins.yaml (every Pi/Pico pin + I²C address), robot.yaml, field.yaml, dot_cards.yaml, vision.yaml, scoring.yaml, mission_sequence.yaml
deploy/     setup_pi.sh, wro-robot.service (autostart), competition_mode.sh
tools/      bring-up on the robot (all also run with --sim): hw_check.py, teleop.py, motion_test.py,
            field_test.py, flash_pico.sh, calibrate_hsv.py, bench_vision.py
            PC: sim_batch.py, score_calc.py, bom_total.py, export_stl.sh, video/
tests/      69 pytest tests (vision, planning, control, firmware, pin map, hardware layer, bring-up tools, full simulated runs)
t-photos/ v-photos/ video/ schemes/ models/ other/   WRO template folders (photos/videos TODO)
```

## Quick start
**On any PC (simulation):**
```bash
pip install -r requirements.txt opencv-python-headless       # (adafruit-* packages are only needed on the Pi)
python3 -m pytest -q                                                       # 69 tests
python3 code_mission_1.py --sim --no-wait --seed 3                        # CODE MISSION 1, one simulated run, scored
python3 code_mission_2.py --sim --no-wait --seed 3                        # CODE MISSION 2
PYTHONPATH=src python3 tools/sim_batch.py 2 20                             # 20 random Mission 2 setups
WRO_SIM_STRESS=2 PYTHONPATH=src python3 tools/sim_batch.py 1 20            # same with doubled noise
python3 tools/score_calc.py      # expected score per strategy
python3 tools/bom_total.py       # BOM total
bash tools/export_stl.sh         # re-export STLs and renders (needs OpenSCAD)
```

**On the robot:** follow [`docs/07_bringup_guide.md`](docs/07_bringup_guide.md) step by step. Short version:
1. Wire it as in `config/pins.yaml` / `docs/07` §0, then `sudo bash deploy/setup_pi.sh` and `bash tools/flash_pico.sh`.
2. `sudo systemctl stop wro-robot`, then `python3 tools/hw_check.py` (bench), `tools/teleop.py`, `tools/motion_test.py …` (calibration).
3. On the map: `python3 tools/field_test.py station | cards | cones | pick U5 | trip U5`, then the full runs:
   **`python3 code_mission_1.py`** and **`python3 code_mission_2.py`** (they wait for the start button).
4. Competition: `sudo bash deploy/competition_mode.sh on 1`, power on: two beeps, LED blinks. Press start.

## Results so far (simulation, official field and scoring, Surprise Rule excluded)
| | Mission 1 – Route Replanning | Mission 2 – Product Classification |
|---|---|---|
| 20 random setups, nominal noise | **89.0 / 100** mean (87–100) | **98.8 / 100** mean (90–100) |
| 20 setups, all noise doubled | 78.5 | 95.2 |
| Rule violations (cone touched, blocked aisle entered) | 0 | 0 |

Strategy estimate including real-world risk: **≈150 of 200** (`docs/03_strategy.md`).

## ✅ Done
* All official 2027 sources read and summarised with page numbers. Field, cards and scoring are
  encoded as YAML.
* Three strategies compared with the official scoring; strategy B chosen.
* Robot v3: parametric CAD and 9 printable STLs, BOM with links ($630), text wiring diagram,
  Pi and Pico pin tables, power budget, e-stop.
* Pico firmware: wheel speed control, encoders, PIO stepper, watchdogs, e-stop sensing.
* Pi software for both missions, including:
  * station detection, dot-card reading, cone / blocked-aisle detection, A* re-planning;
  * precise pick and place with visual re-localisation, product classification;
  * adaptive time management and parking.
* Simulator with collisions, rule violations and the official scorer; 69 tests.
* Pi setup with autostart (systemd), competition mode script, test plan, engineering documentation.

## ⚠️ Untested (needs the real robot)
* **Nothing has run on hardware.** The firmware has only been compile-checked as Python
  (MicroPython specifics: PIO and IRQs are untested). The Pi HAL (`pi_io.py`) has never talked to
  real sensors; it is only tested against fake drivers, and the bring-up tools only in the simulator.
* The vision has only been tested on **synthetic images**: real lighting, the mat print, motion
  blur and the real product shapes are untested.
* The real box/tine fit, the stepper's step loss, the caster behaviour, battery life and the
  thermals are untested.
* CAD parts have not been printed. Hole patterns for the motor brackets, the Pi and the caster
  should be checked against the real parts before printing.

## 📝 Assumptions (also marked in the files)
* Mat dimensions marked **[MAT]** in `config/field.yaml` were measured on the mat PDF (±5 mm).
  The aisle travel line (200 mm from the rack front) and all poses are **[ours]**.
* Prices are list prices as known in Dec 2026, without access to the vendor sites. Links are
  searches or product pages. **Re-check before ordering.**
* The robot mass (≈1.4 kg) and the centre of mass are CAD estimates.
* Product shapes are taken from the official 3D kit. Colours and HSV thresholds are placeholders
  until calibrated (T-F4).
* The Surprise Rule (+50 per mission) is announced on competition day and is not in the software.
* Simulator noise levels are engineering guesses; the stress mode doubles them to show the margin.

## ▶️ Next steps for the team (in order)
1. **Create the public GitHub repo** and push this history:
   `git remote add origin https://github.com/<you>/wro-2027-fe-smart-warehouse.git && git push -u origin main`.
   The automated session could not create it (the GitHub integration had no permission). GR 7.5:
   the repo must be public.
2. Print the official mat and 3D elements; **check `config/field.yaml` on the real mat** (T-F1).
3. Order the parts (re-check prices); print the STLs; build; run test Stages 1–2 (bench, motion).
4. Calibrate the camera, HSV and track width; run Stage 3 (field), then Stage 4 (20 full runs per mission).
5. Fill the documentation TODOs:
   * team and robot photos (`t-photos/`, `v-photos/`);
   * wiring photo (`schemes/`);
   * one video per mission with ≥ 30 s of autonomous operation (`video/video.md`, GR 7.18);
   * real test results;
   * **the AI-use evaluation paragraph** (GR 7.21).
6. Keep committing on different dates as you build (GR 7.14). Tag the competition version
   (`git tag -a v1.0-competition`, GR 7.15).
7. Practise for the Surprise Rule: keep the mission code modular (`missions/standard.py`).

## AI use and external resources
This repository was produced with substantial help from an AI coding assistant (Claude, Anthropic).
The disclosure required by GR 7.20–7.21 is in
[`docs/06_engineering_documentation.md` §VI](docs/06_engineering_documentation.md#vi-external-resources-and-ai-use-gr-p-1213-720722).
The team must add how it verified and adapted the outputs.
