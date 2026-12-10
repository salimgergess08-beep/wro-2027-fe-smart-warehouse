# WRO 2027 Future Engineers – Smart Warehouse · Raspberry Pi 5 forklift robot

Autonomous car-like **forklift** for the WRO 2027 Future Engineers "Smart Warehouse" challenge
(age group 18–23). Built around a **Raspberry Pi 5 (8 GB)** with Camera Module 3 Wide, OpenCV and
picamera2. A Raspberry Pi Pico 2 handles the real-time motor, encoder, stepper and safety I/O.
**Budget: $591 of $700.**

![CAD render](cad/assembly_preview.png)

> ## ⚠️ Read first: what the official sources were and were not
> This repository was produced in one autonomous work session. That session's network policy
> **blocked `wro-association.org` and `link.wro-association.org`**, so **none of the five official
> PDFs** (General Rules, Game Rules, Game Mat, Dot Cards, Documentation Rubric) or the challenge
> page could be read. No unofficial mirrors were used and **no 2027 rule was invented**.
>
> What *was* available and used: the **official game-object kit** `ppatlux/wro-fe-smart-warehouse`
> v1.0.2 (HP Robots / WRO). Its STL files and assembly manual give exact dimensions of the racks,
> shelf heights, boxes (pallet legs!), workbench, cones and items.
>
> **Step 1 for your team:** run `bash tools/fetch_official_docs.sh` on a normal connection and
> fill in every **[TO FILL]** in `docs/01_rules_summary.md`. Most of the design is parameterised,
> so the official numbers go into YAML files, not code.

## Contents (in the order the work was done; one git commit per step)

| Step | File(s) | Status |
|---|---|---|
| 1. Rules summary | [`docs/01_rules_summary.md`](docs/01_rules_summary.md), `tools/fetch_official_docs.sh` | Partial: object data **verified** from the official STL; rules marked [PRIOR-SEASON] or [TO FILL] |
| 2. Game-mat analysis | [`docs/02_game_mat_analysis.md`](docs/02_game_mat_analysis.md) | From the official render + STL; mat PDF missing |
| 3. Strategy | [`docs/03_strategy.md`](docs/03_strategy.md), `config/scoring.yaml`, `tools/score_calc.py` | Done. Expected score on a placeholder point model. |
| 4. Robot design | [`docs/04_robot_design.md`](docs/04_robot_design.md), [`docs/bom.csv`](docs/bom.csv), [`cad/forklift.scad`](cad/forklift.scad), [`cad/stl/`](cad/stl) (12 parts) | Done (v2 after the simulation finding) |
| 5. Code + test plan + Pi setup | `src/wro_fe/`, `firmware/pico/main.py`, `tests/`, `deploy/`, [`docs/05_software.md`](docs/05_software.md), [`docs/05_test_plan.md`](docs/05_test_plan.md), [`docs/05_pi_setup.md`](docs/05_pi_setup.md) | Done. Tested in simulation only. |
| 6. Engineering documentation | [`docs/06_engineering_documentation.md`](docs/06_engineering_documentation.md) + template folders | Done (prior-season rubric structure); photos/videos TODO |
| 7. This README | – | Done |

## Quick start
```bash
pip install opencv-python-headless pyyaml pytest
python3 -m pytest -q                                   # 33 tests (vision, planning, control, firmware, full sim run)
PYTHONPATH=src python3 -m wro_fe.main --sim --no-wait  # one simulated match, log in runs/
PYTHONPATH=src python3 tools/sim_batch.py 10           # reliability over 10 noisy runs
python3 tools/bom_total.py                             # BOM total
python3 tools/score_calc.py                            # expected score per strategy
bash tools/export_stl.sh                               # re-export STLs (needs OpenSCAD)
```
On the robot: see [`docs/05_pi_setup.md`](docs/05_pi_setup.md) (`sudo bash deploy/setup_pi.sh`; the
robot autostarts and waits for the start button).

## Design in one paragraph
The official boxes stand on two leg strips that leave a **55 mm × 10 mm tunnel** facing the aisle,
a pallet (measured from the official STL). So the robot is a forklift: one **40 × 3 mm aluminium
tine** on a **stepper + belt + MGN9 rail lift** (tine 45–246 mm: workbench, rack levels 1 and 2), on
an **Ackermann** base (130 mm wheelbase, rear 25D encoder gearmotor, servo steering). The **Pi 5**
runs the vision (dot cards, box face, shelf lip, cones, items), A* planning on a field graph with
cone re-planning, Stanley line tracking, model-predicted multi-point turns and visual
re-localisation at every box. The **Pico 2** runs the 200 Hz wheel PID, encoder IRQs, PIO step
generation, servo PWM and a 250 ms safety watchdog. Size **296 × 190 × 291 mm**, ~1.44 kg (est.).

## ✅ What's done
* Verified object geometry from the official 3D kit: shelf heights ≈135/225/315 mm, box 100 × 80 ×
  50 mm with a 55 × 10 mm fork tunnel, workbench top ≈45 mm, cone Ø85 × 120 mm, items 40 × 40 × 30 mm.
* Three strategies compared; **B (odometry + IMU + local vision servoing)** chosen.
* Full parts list with links/prices: **$591** (Pi 5 8 GB, Active Cooler, Camera Module 3 Wide, Pico 2,
  sensors, power, charger included).
* Parametric OpenSCAD chassis + 12 STLs, envelope checked in CAD (296 × 190 × 291 mm).
* Text wiring diagram with every Pi 5 GPIO and Pico pin, power budget.
* Python package (`src/wro_fe`): HAL (real + simulator), vision, planning, control, missions,
  runner, entry point. Pico 2 MicroPython firmware with serial protocol and watchdogs.
* 33 passing unit tests. Simulator: **19/20 tasks served over 10 noisy runs, mean 149 s**.
* Pi OS setup script, systemd autostart, competition-mode script, HSV calibration tool, test plan.

## ⚠️ What's untested
* **Nothing has run on real hardware.** No Pi, Pico, camera or sensor was available. All
  hardware code (`hal/pi_io.py`, `firmware/pico/main.py`, `deploy/*`) is written to the
  documented APIs but has **never been executed**. Expect first-boot bugs.
* Vision was tested only on **synthetic images** (dot cards, item silhouettes). HSV thresholds
  are starting values.
* The steering/Stanley gains, PID gains and servo calibration are guesses tuned in the simulator.
* The CAD was never printed. Tolerances (bearing pockets, rail screws, servo pocket) need a test print.
* Prices and links were not re-checked online (vendor sites unreachable from the session).
* **The simulator still records ~10 grazing body contacts per run** with racks/workbench, mostly
  during multi-point turns in the *estimated* 480 mm aisles. The real aisle width decides whether
  this is a problem (test T-F2).

## 📝 What's assumed (verify each one)
| # | Assumption | Where it lives |
|---|---|---|
| A1 | Robot limits 300 × 200 × 300 mm, 1.5 kg, car-like steering, no wireless, power switch + start button (prior seasons) | `docs/01_rules_summary.md` §2, `config/robot.yaml` |
| A2 | The robot may not grow after the start → top rack level not reachable | `docs/04_robot_design.md` |
| A3 | Missions = move boxes like a forklift (H1), cards encode tasks (H2), items to identify (H3), cones block aisles (H4), park at the end (H5) | `docs/01_rules_summary.md` §5 |
| A4 | Field layout (mat 3000 × 2000, rack positions, aisles ~480 mm, workbench position) is **estimated from the render** | `config/field.yaml` (`official: false`) |
| A5 | Dot cards: 3 × 3 dot grid, portrait, read at the start; pattern→task table empty | `config/dot_cards.yaml` |
| A6 | 3-minute run limit; 1 point per task (placeholder) | `config/robot.yaml`, `config/scoring.yaml` |
| A7 | Boxes stand flush with the shelf face, narrow side to the aisle (official manual v1.0.1) | `geometry.py` |
| A8 | Age group 18–23 as given by you; FE was historically 14–22 | `docs/01_rules_summary.md` §1 |
| A9 | GitHub repo could not be created from the session (integration lacked permission) → delivered as a local git repo + zip | see below |

## 🚀 Next steps for the team (priority order)
1. **Get the official PDFs** (`tools/fetch_official_docs.sh`). Fill in `docs/01_rules_summary.md`,
   `config/field.yaml`, `config/dot_cards.yaml` (`grid` + `table`), `config/scoring.yaml`. Then
   re-run `tools/score_calc.py` and update `docs/03_strategy.md`.
2. **Re-check A1/A2** against the 2027 General Rules. If the robot may extend, design the
   telescopic 2nd lift stage for level 3. If the limits differ, change `cad/forklift.scad` parameters.
3. **Order parts** (`docs/bom.csv`, verify prices). Print a test piece of each bearing/servo pocket first.
4. Build and go through **`docs/05_test_plan.md` stage by stage**: bench → motion → field → full runs.
5. Print the official field kit (`ppatlux/wro-fe-smart-warehouse`) and **measure the aisles**
   (T-F2). If the multi-point turn doesn't fit, shorten `leg_mm`, change the approach, or shorten
   the robot.
6. Calibrate HSV at the venue (`tools/calibrate_hsv.py`) and lock the camera exposure.
7. Add real photos/videos, draw the schematic (`schemes/`), and map the documentation onto the
   **2027 rubric** headings.
8. Push this repo to GitHub (it must be public for judging in prior seasons):
   ```bash
   # create an empty repo named wro-2027-fe-smart-warehouse on github.com first, then:
   git remote add origin https://github.com/<user>/wro-2027-fe-smart-warehouse.git
   git push -u origin main
   ```

## Repository layout
```
cad/            forklift.scad (parametric), stl/ (12 printable parts), renders
config/         robot, field, dot_cards, vision, mission_sequence, scoring (YAML)
deploy/         setup_pi.sh, wro-robot.service (autostart), competition_mode.sh
docs/           01–06 step documents, bom.csv
firmware/pico/  main.py – Pico 2 MicroPython real-time firmware
src/wro_fe/     Pi 5 Python package (hal, vision, control, planning, missions, main)
tests/          pytest suite (+ synthetic image generators)
tools/          fetch docs, BOM total, score calc, sim batch, HSV calibration, STL export, vision bench
t-photos/ v-photos/ video/ schemes/ models/ other/   WRO FE template folders
```

## Credits and licences
Game-object dimensions were measured from the official HP Robots / MORAVIA Consulting "Smart Warehouse
set" for WRO Future Engineers (CC BY-NC-SA 4.0). No files from that kit are redistributed here.
Our own code and CAD: choose a licence (e.g., MIT for code, CC BY-SA for CAD) before publishing.
