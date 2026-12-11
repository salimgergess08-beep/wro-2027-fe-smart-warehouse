# Engineering Documentation – WRO 2027 Future Engineers "Smart Warehouse" (Advanced, 18–23)

This is the **main Engineering Documentation** (GR p. 11 §7.6). It is organised by the five
equally weighted criteria of the official *Future Engineers 2027 Documentation Rubric*
(GR p. 13 §7.29; rubric pp. 1–3): A = 20, B = 15, C = 10, D = 0 points each. Every section
covers the topics GR p. 12 §7.16 requires and links to the detailed files.

> **Status (11 Dec 2026).** Design, CAD, firmware, software and simulator are complete.
> **No physical robot has been built yet.** Every "result" below comes from the simulator or
> from calculation, and is labelled that way. Items marked **TODO-TEAM** must be added by the team
> (photos, videos, real measurements). Without them, criteria I, II and IV cannot reach level A.

| GR 7.16 topic | Where |
|---|---|
| Overall approach | §0 |
| Mechanical structure, mobility, object handling | §I, `docs/04_robot_design.md` §1, §4 |
| Electrical system, power, controllers, sensors | §II, `docs/04_robot_design.md` §2–3, §5 |
| Software architecture, control, navigation, localisation, route planning | §III, `docs/05_software.md` |
| Environment and object detection, recognition, classification | §III.3 |
| Mission strategy | §III.4, `docs/03_strategy.md` |
| Integration, testing, failures and improvements | §IV, `docs/05_test_plan.md` |
| External resources and AI use | §VI |

---

## 0. Team and overall approach
* **Team:** TODO-TEAM: names, ages (18–23), country, coach. **Team photo: TODO-TEAM** (`t-photos/`, GR 7.17).
* **Challenge (GaR):**
  * Advanced age group, two missions, 180 s each, 200 points without the Surprise Rule.
  * **Mission 1, Route Replanning:** read the dot-card orders, avoid the two aisles blocked by
    cones, bring the ordered boxes from the racks to the workbench.
  * **Mission 2, Product Classification:** recognise the product in each box on the workbench
    and store it in the right rack row.
  * Both missions end parked on a charging station.
* **Approach in one sentence:** a small **differential-drive forklift** that turns on the spot
  inside the 400 mm aisles and has one stepper-driven fork tine. A Raspberry Pi 5 does vision and
  planning; a Pico 2 does real-time motor and lift control.
* **How we worked:** official rules first (`docs/01_rules_summary.md`, page-cited), then the mat
  geometry as numbers (`config/field.yaml`, `docs/02`), then an expected-score comparison of three
  strategies (`docs/03`), then the design.
  * Every design number is checked by a test or by the simulator before it is built.
  * The design went through **three versions** (see §IV.2).

## I. Mechanical Design, Mobility and Manipulation
**Photos of the robot (front, rear, both sides, top, bottom; GR 7.17): TODO-TEAM** → `v-photos/`.
Until they exist, the drawings are `cad/assembly_preview.png`, `cad/assembly_side.png` and
`cad/assembly_top.png`. All parts are in `cad/forklift.scad` (parametric) with STLs in `cad/stl/`.

### I.1 Key constraint → architecture
The aisles between the racks are **400 mm** wide (GaR p. 9). A box can only be picked by facing
the rack *from inside* the aisle, so the robot must turn 90° inside 400 mm **while carrying a box**.
This one constraint decided the drive:

| Alternative | Turn inside a 400 mm aisle with a box? | Decision |
|---|---|---|
| Ackermann car (our v1/v2) | needs a 3–5-point turn; the simulator showed ~10 rack contacts per run | rejected |
| Mecanum / omni | yes, plus strafing; but poor odometry (roller slip) and 4 motors, which costs money and current | rejected |
| **Differential drive + 2 casters** | **yes, on the spot**, if every point stays inside r ≤ 180 mm | **chosen** |

The rules allow any platform and construction (GR p. 7 §5.1–5.3) and only limit size and mass (GR p. 8 §5.6–5.8), so no car-like drive is required.

### I.2 Dimensions and the swept-radius rule
* Robot 342 × 236 × ≈418 mm (limit 500³, GR 5.6); estimated mass ≈ 1.4 kg (limit 6 kg, GR 5.8).
* **Every point, the fork tip and the corner of a carried box included, is within 180 mm of the
  turning centre** (tine tip at 170 mm, box corner at 179.5 mm). This leaves 20 mm per side in the
  aisle. The rule is a unit test (`test_turn_radius_rule`) and is checked in the simulator's
  collision model.

### I.3 Drive: torque and speed
Motors: Pololu 25D 47:1 HP 12 V with encoders; wheels 70 mm; track 210 mm.
* Free speed ≈ 210 rpm × π × 70 mm ≈ **770 mm/s**. We use 600 mm/s cruise, 400 mm/s in aisles
  and 150 mm/s on the final approach, which keeps 20 % headroom for the speed controller.
* Required torque, for a robot of 1.6 kg with a box, at 0.7 m/s² acceleration and rolling
  resistance 0.05 g:
  * F = 1.6 × (0.7 + 0.49) ≈ 1.9 N.
  * Per wheel: 0.95 N × 35 mm ≈ **0.033 N·m**, which is under 10 % of the motor's stall torque
    (≈ 0.6 N·m). The motors never run near stall, so the speed stays stable under load.
* Resolution: 2248.8 counts per wheel revolution → **0.098 mm per count**.
* Stability: the centre of mass is ≈ 18 mm behind the axle, so the rear caster carries the weight.
  The front anti-tip caster sits 3 mm above the floor and only touches under hard braking with a
  raised box. The acceleration limit (700 mm/s²) was chosen to keep it off the floor in the
  simulator.

### I.4 Manipulation: the fork
| Measured from the official STL kit | Consequence |
|---|---|
| The box has a **55 × 10 mm tunnel** underneath | single tine **30 × 3 mm**: ±12.5 mm lateral tolerance, 3.5 mm vertical clearance each side |
| Rack middle level at 225 mm; workbench top at 45 mm | lift travel 200 mm (tine underside 45 to 245 mm) |

* Lift: NEMA17 pancake stepper, GT2 belt, MGN9 rail, 1/8 microstep → **0.025 mm per step**.
  Homing to a limit switch gives repeatable heights without an encoder.
* Pick sequence: tine 3.5 mm above the shelf, insert 95 mm, lift 12 mm, back out. A microswitch
  confirms the box is seated.
* **Trade-off:** a 40 mm tine is stiffer, but its ±7.5 mm tolerance failed about 1 pick in 8 in
  simulation (it pushed the box), so we chose 30 mm. Tine deflection with a 150 g box at 100 mm
  is < 0.1 mm (aluminium, 30 × 3 section), which is negligible.

### I.5 Reproducibility
`cad/forklift.scad` (OpenSCAD, all dimensions are named parameters) → `tools/export_stl.sh`
produces all STLs and the drawings. The BOM is in `docs/bom.csv` (total **$630**). Assembly
order: `docs/04_robot_design.md` §4.

## II. Power, Electronics and Sensor Architecture
Full wiring diagram, Pi and Pico pin tables: `docs/04_robot_design.md` §3.
**Photo of the real wiring: TODO-TEAM** → `schemes/`.

### II.1 Architecture
```
 3S LiPo 2200 mAh ─ main switch ─┬─ D36V50F5 5 V/5.5 A ─► Pi 5 (GPIO 5 V) ─USB─► Pico 2 (3.3 V logic)
                                 │                        │  CSI: Camera Module 3 Wide
                                 │                        │  I²C: BNO085, 3× VL53L1X (XSHUT), INA219
                                 └─ E-STOP (latching) ─ VMOT ─► 2× DRV8874 (wheels) + TMC2209 (lift)
```
* **Why a Pico next to the Pi?** Linux is not real-time.
  * The Pico runs the two wheel speed loops at 200 Hz.
  * It counts 4× quadrature encoder edges in interrupts (up to ~16 kHz per wheel at full speed).
  * It produces the step pulses in PIO.
  * It **stops everything 250 ms after the last command**, so a crashed or slow Pi cannot drive
    the robot into a cone.
* **Why a hardware e-stop on VMOT?** It stops the motion without any software (GR p. 10 §6.18),
  while the Pi keeps its log.

### II.2 Power budget
* Typical draw ≈ 14 W, peak ≈ 46 W (`docs/04` §3.3).
* Battery: 24 Wh, about 1.5 h, i.e. about 30 runs. The INA219 logs voltage and current; the
  software warns below 10.2 V.
* The Pi 5 needs a 5 A supply and has to be told so (`usb_max_current_enable=1`,
  `docs/05_pi_setup.md`).
* Active cooler fitted. Pass criterion: `vcgencmd get_throttled` = 0 under load (test T-B1).

### II.3 Sensors: choice, placement, limits, calibration
| Sensor | Placement and why | Known limits → mitigation | Calibration |
|---|---|---|---|
| Camera Module 3 **Wide** (120°) | on a 400 mm mast, pitched 45° down: sees the floor cards, the aisle mouths and *into* the open boxes from one pose | lighting changes colours → fixed exposure and white balance; perspective → homography from `CameraModel` | intrinsics (checkerboard), HSV per venue (`tools/calibrate_hsv.py`) |
| BNO085 (game rotation vector) | centre of the deck | drift ≈ 0.5°/min → re-localised at every rack approach; no magnetometer (steel in the venue) | static bias at boot |
| 2× wheel encoders | on the motors | slip → IMU heading is used for rotation, encoders only for distance | track width from a 10-turn spin (T-M1) |
| 3× VL53L1X ToF | left and right at 135 mm height (they see the walls but not the 45 mm high workbench); front at fork level | 27° cone, ±5–10 mm noise → median of 5 readings; long mode | offset against a wall at 300 mm |
| Box-seated microswitch | in the fork carriage | none significant | – |

### II.4 Failure modes considered
| Failure | Detection | Reaction |
|---|---|---|
| Pi hangs | Pico command watchdog | motors stop in 250 ms |
| Pico hangs | hardware watchdog | reboot with outputs off |
| Motor driver fault | DRV8874 nFAULT (GP5) | flag → mission aborts, robot halts |
| Lift misses steps | box-seated switch disagrees | retry once, then skip the box |
| Brown-out | INA219 voltage | warning; drive acceleration limited |

## III. Software Architecture, Autonomous Navigation and Perception
Details and the architecture diagram: `docs/05_software.md`. All code is in `src/wro_fe/`,
commented per module; the firmware is in `firmware/pico/main.py`.

### III.1 Structure (layers)
`missions` → `primitives` → `planning` / `control` / `perception` → `hal` (real `pi_io` **or**
`sim_io`).
* Missions only call the HAL interface, so the **same mission code runs on the robot and in the
  simulator**.
* That is why 61 automated tests and hundreds of simulated runs are possible without hardware.

### III.2 Localisation and navigation
* **Odometry:** encoder distance + IMU yaw.
* **Absolute corrections:**
  * the side ToF sensors measure the walls at the start (they also tell station A from station C);
  * the front ToF measures the workbench;
  * at every rack unit, the camera measures the **box face** (range from its known width, lateral
    offset, tilt) and re-localises the pose.
  * Drift therefore never builds up across trips.
* **Route planning:** A* on a graph of lanes, the corridor, aisle nodes and workbench nodes
  (`planning/graph.py`). When the cones are seen, both blocked aisles are removed from the graph.
* **Motion:** turn on the spot with a trapezoid profile; line following with heading plus
  cross-track feedback; sideways shift (turn 90°, drive, turn back) for lateral corrections of a
  few millimetres.

### III.3 Perception
| Task | Method (OpenCV) | Robustness |
|---|---|---|
| Dot cards | find the white card (aspect 1.5) → perspective-warp → 3×3 grid sample → match against the 9 official patterns | vote over 5 frames; duplicate or missing unit → re-read closer; tested on all 9 cards × 4 angles |
| Cones | HSV mask in the aisle-mouth regions, projected to the floor | only 2 legal layouts exist ({2,4} or {3,1}), so the result is snapped to the nearer one; if unsure, both are treated as blocked |
| Box face | HSV mask → contour → range from width, lateral offset from centroid, tilt | gated to the expected range ±90 mm; averaged |
| Products | contour inside the box: vertices and circularity → block, cylinder, pyramid | 3 looks; a type seen 3+ times triggers a re-check; close-up second look before the pick |

### III.4 Mission strategy and edge cases
* Strategy B was chosen from three options (`docs/03_strategy.md`; expected 150 of 200).
* Mission flow: `docs/05_software.md`.

| Situation | Behaviour |
|---|---|
| Not enough time for the next trip | adaptive check (measured trip mean + time to park + 3 s) → park instead |
| Card unreadable | re-read from 80 mm closer, then skip that order |
| Target rack unit occupied (M2) | next free unit in the right row, otherwise any free unit |
| Pick fails (switch open) | back out, re-measure, retry once |
| E-stop pressed or run time over | halt immediately; nothing moves until restarted |

### III.5 Performance (simulator, official field and scoring)
| | M1 /100 | M2 /100 |
|---|---|---|
| 20 random setups | **89.0** mean | **98.8** mean |
| Doubled noise | 78.5 | 95.2 |

0 rule violations in all runs. Real-robot numbers: TODO-TEAM (T-R1).

## IV. Systems Integration, Testing and Engineering Decisions
### IV.1 How the subsystems interact (examples)
* **Mechanics → software:** the 180 mm swept radius is a config value (`robot.yaml: r_max`), and
  a test fails if the CAD numbers break it.
* **Fork tolerance → vision accuracy:** the ±12.5 mm tine tolerance sets the lateral alignment
  tolerance (3 mm when picking), and that tolerance sets the camera requirement: ±2 mm at 300 mm,
  test T-F5.
* **Sensor height → mission logic:** the side ToF sensors at 135 mm see walls but not the
  workbench, which makes station detection unambiguous.
* **Electronics → safety:** the e-stop cuts VMOT, the Pico senses it, the Pi aborts the mission.

### IV.2 Iterations (versions), failures and corrective actions
| Version | Change | Reason (evidence) |
|---|---|---|
| v1 | Ackermann car, 40 mm fork | first concept before the official rules were published |
| v2 | official field geometry applied | aisles turned out to be 400 mm: the car needed 3–5-point turns with ~10 contacts per simulated run |
| **v3** | differential drive, r ≤ 180 mm, 30 mm tine, insert 95 mm | turn on the spot; 0 contacts in 40 nominal runs |

Software failures found in simulation, and their fixes: `docs/05_software.md`, "Bugs the
simulator found" (heading flip at station C, reverse steering sign, box pushing, wrong box used
for re-localisation, carried box hitting the rack, missed parking).

### IV.3 Testing
`docs/05_test_plan.md`:
* Stage 0 (software and simulator) is **done**.
* Stages 1–4 (bench, motion, field, full runs) have pass criteria but no results yet: **TODO-TEAM**.

### IV.4 Risks
`docs/03_strategy.md` §4 (risk register) and the failure-mode table in §II.4.

## V. Reproducibility, Documentation and Repository Quality
* **Repository map and run instructions:** `README.md`.
* **Setup from a blank SD card:** `docs/05_pi_setup.md`.
* **Build:**
  * CAD: `cad/forklift.scad` → `tools/export_stl.sh`;
  * BOM: `docs/bom.csv`;
  * wiring and pins: `docs/04` §3.
* **Configuration:** `config/*.yaml` (every number with a comment and a source).
* **Verification:** `python3 -m pytest -q`; `tools/sim_batch.py`.
* **Version history (GR 7.14):**
  * the history has one commit per engineering step (rules → mat → strategy → design →
    software → documentation), with revisions;
  * the team must keep committing **on different dates** as the robot is built and tested.
* **Competition version (GR 7.15):** tag it before the event, e.g. `git tag -a v1.0-national -m
  "competition version"`, then `git push --tags`. **TODO-TEAM.**
* **Videos (GR 7.18):** one per mission, ≥ 30 s of autonomous operation, public link in
  `video/video.md`. **TODO-TEAM.**

## VI. External resources and AI use (GR p. 12–13 §7.20–7.22)
### External resources
| Resource | Use | Integration |
|---|---|---|
| WRO 2027 official rules, mat, dot-card PDFs and 3D element kit (github.com/ppatlux/wro-fe-smart-warehouse) | field geometry, box tunnel size, rack heights, card patterns | measured into `config/field.yaml` and `config/dot_cards.yaml` |
| OpenCV, NumPy, picamera2, PyYAML, pyserial (open source) | vision, maths, camera, config, serial | Python dependencies (`requirements.txt`) |
| MicroPython (Pico 2) | firmware runtime | `firmware/pico/main.py` |
| OpenSCAD | CAD | `cad/forklift.scad` |
| Vendor datasheets (Pololu, TI DRV8874, Trinamic TMC2209, ST VL53L1X, CEVA BNO085) | pinouts, limits | `docs/04` |

No pretrained models or datasets are used. The classifier is hand-written contour geometry.

### Use of AI tools (GR 7.21)
| | |
|---|---|
| **Tool** | Claude (Anthropic), used as an autonomous coding and engineering assistant in Claude Code. |
| **Purposes** | Summarising the official rules with page references; turning the mat into coordinates; strategy scoring; first versions of the CAD, BOM, wiring tables, firmware, mission software, simulator, tests and these documents. |
| **Parts substantially supported** | Practically the whole first version of this repository (see the commit history up to the competition tag). |
| **How the team evaluated it** | TODO-TEAM. Required before submission: describe how you checked the rules summary against the PDFs, measured the real mat (T-F1), verified prices, built and tested the robot (Stages 1–4), and which parts you changed. GR 7.23: judges evaluate *your* understanding, so every team member must be able to explain each module. |
