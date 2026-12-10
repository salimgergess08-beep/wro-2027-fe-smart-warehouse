# Step 6 – Engineering documentation

> **Rubric note.** The 2027 Documentation Rubric PDF could not be downloaded (see the source
> status box in `01_rules_summary.md`). This document follows the criteria of the
> **prior-season Future Engineers rubric** and the official WRO FE GitHub template folders
> (`t-photos`, `v-photos`, `video`, `schemes`, `src`, `models`, `other`), which this repository
> mirrors. When the 2027 rubric is available, re-order the sections to match its criteria
> one-to-one and fill the "Evidence" columns.

## 0. Team and project overview
* **Team:** _names, ages (18–23), country_ (TODO). Coach: _name_.
* **Challenge:** WRO 2027 Future Engineers, "Smart Warehouse". An autonomous car-like vehicle
  must work in a warehouse with 3 racks (3 levels), 9 pallet-style boxes, a workbench, 4
  maintenance cones, cube/cylinder/pyramid items and dot cards (objects verified from the official
  3D kit).
* **Our answer:** a **Raspberry Pi 5 forklift**: Ackermann car base, single 40 mm stepper-driven
  fork, mast-top Camera Module 3 Wide, Pico 2 for real-time I/O. Cost: **$591**.

---

## 1. Mobility management
*(Rubric topics: motors and chassis choice, steering geometry, drive train, 3D parts, how the design was improved.)*

| Topic | Decision | Engineering reason | Evidence |
|---|---|---|---|
| Vehicle type | 4 wheels, rear drive axle, front Ackermann steering | Required by FE (car-like); Ackermann reduces tyre scrub in turns | `cad/forklift.scad` (knuckle arm angle = atan(half-track / wheelbase)) |
| Drive motor | Pololu 25D 20.4:1 **LP** 12 V + 48 CPR encoder | 500 rpm × π × 70 mm ≈ 1.8 m/s top speed is far more than needed. LP = low current (1.1 A stall), so a small DRV8874 driver suffices. 979 counts/wheel rev → 0.22 mm resolution for precise pallet entry. | BOM line 7 |
| Drive train | Motor parallel to the axle, m=1 20:20 spur gears to a 6 mm D-shaft on 626 bearings | Keeps the motor above the plate (ground clearance 18 mm) and out of the fork area | `cad/stl/rear_bearing_block.stl` |
| Steering | Standard metal-gear digital servo, 32° max, M3 ball-link tie rods | Min. turning radius 208 mm, needed for the aisles | test T-M3 |
| Lift | NEMA17 pancake + GT2 belt + MGN9 rail, ~200 mm travel, tine **45 → 246 mm** | Steppers give repeatable heights with no position sensor. The pallet tunnel is only 10 mm high (STL-measured), so ±0.05 mm resolution matters. | T-B7, T-F5 |
| Fork | One 40 × 3 mm aluminium tine, 95 mm exposed, chamfered tip | Box tunnel 55 × 10 mm → ±7.5 mm lateral, +7 mm vertical clearance | Step 1 §4.1 |
| Chassis | PETG base plate + upper deck + mast, all parametric OpenSCAD | Change one number (e.g. `wheelbase`) and re-export | `tools/export_stl.sh` |
| **Design iteration** | v1 (fork 60 mm, mast at x = 175): simulation showed the body hitting the rack/workbench before the tine reached the box's centre. **v2** moved the mast back between the front wheels and lengthened the tine. | Found by the simulator's collision check before anything was printed | git history: commit "Step 5 … fork-reach redesign"; `docs/04_robot_design.md` |

Envelope **296 × 190 × 291 mm**, estimated **1.44 kg** (limits [PRIOR-SEASON] 300 × 200 × 300 mm,
1.5 kg). Photos: `v-photos/` (TODO after the build).

## 2. Power and sense management
*(Rubric topics: power source, power distribution, sensors chosen and why, wiring diagram, BOM.)*

* **Power:** 3S LiPo 2200 mAh → fuse → main switch → three branches: **5 V/5.5 A buck → Pi 5**
  (5 A configured in EEPROM), **6 V buck → servo** (isolated, so a servo stall can't brown out the
  Pi), raw battery → motor driver and stepper driver. INA219 measures battery V/A; the software
  stops at 10.2 V. Power budget ~14 W typical → ~1.5 h per charge. Details: `04_robot_design.md` §3.3.
* **Sensors and why:**

| Sensor | Used for | Why this one |
|---|---|---|
| Camera Module 3 **Wide** (IMX708, 120° diagonal) on the mast, 30° down | Dot cards, box face (range/lateral/tilt), shelf lip, cones, items | Pi 5 native CSI. Wide FOV sees the box at 100 mm range. Fixed exposure/WB for stable colours. |
| BNO085 IMU | Heading (game rotation vector) | On-chip fusion: < 1°/3 min drift, no calibration dance |
| Motor encoder | Distance / speed | Counted on the Pico (IRQ), 0.22 mm resolution |
| 3 × VL53L1X ToF | Front: distance to faces; sides: aisle centring | Works in any light, 1.3 m short mode |
| 2 limit switches | Lift home, box-seated confirmation | The simplest reliable "did we pick it?" check |

* **Wiring and pins:** full Pi 5 GPIO and Pico tables in `04_robot_design.md` §3.1–3.2. Schematic
  drawing: `schemes/` (TODO).
* **Why a Pico next to the Pi 5:** deterministic encoder counting, step pulses, a 200 Hz PID and a
  hardware safety watchdog that Linux can't guarantee (`04_robot_design.md` §2).

## 3. Obstacle management (game strategy and software)
*(Rubric topics: strategy for each challenge, flow diagrams, code structure, how obstacles and
randomisation are handled.)*

* **Strategy B** (chosen in `03_strategy.md`): odometry + IMU between named field nodes, plus
  **visual servoing** for the last 250 mm before a box. Expected **78 %** of the (placeholder)
  max score vs 46 % for pure dead reckoning.
* **Flow of one run:**
```
power on ─► systemd starts main.py ─► READY (LED blinks) ─► start button
   └─► home lift ─► read dot card (5-frame vote) ─► task list
         └─► for each task (nearest first, time-checked):
               navigate (A*, cone re-plan) ─► predicted k-turn ─► visual align
               ─► fork to level ─► insert 75 mm ─► lift ─► check seated ─► reverse
               ─► navigate to destination ─► place ─► reverse
         └─► park ─► stop
```
* **Randomisation:** dot cards are read at run time; cones are detected and the graph re-planned.
  The box positions come from the card table. Code structure and mission list: `05_software.md`.
* **Cone ("maintenance") obstacles:** orange HSV → base point projected on the floor through the
  camera model → if within 140 mm of the next edge, block it and re-plan.
* **Safety / failure handling:** every primitive has a timeout (`Abort`). A failed pick is retried
  once. Tasks out of lift range or out of time are skipped. Parking is always attempted. The Pico
  stops the robot if the Pi goes silent.

## 4. Pictures – team and vehicle
`t-photos/` (official + fun team photo) and `v-photos/` (6 sides). **TODO after the build.** CAD
renders `cad/assembly_preview.png` and `cad/assembly_side.png` can be used until then.

## 5. Performance videos
`video/video.md`: YouTube links. **TODO after the build.**

## 6. GitHub utilisation
* One commit per engineering step (rules → mat → strategy → design → software → docs), with
  meaningful messages. Keep committing during the build season. Commit test results
  (`docs/05_test_plan.md`) and tuning changes (`config/*.yaml`) separately, so the history shows
  the engineering process.
* Folders follow the WRO FE template: `src/` (Pi code), `firmware/` (Pico), `models/` → `cad/`,
  `schemes/`, `t-photos/`, `v-photos/`, `video/`, `other/`.
* Automated tests (`tests/`, 33 tests) + simulator (`tools/sim_batch.py`).

## 7. Engineering factor / originality
* **Digital-twin manoeuvre planning:** the same `k_turn` code is run on a noise-free vehicle model to
  predict where a multi-point turn ends, and the turn's start point is shifted so it ends exactly on
  the slot line.
* **Requirements taken from the official CAD:** pallet tunnel (55 × 10 mm), shelf heights (135 /
  225 / 315 mm) and box size were measured from the official STL files, not guessed. They drive
  the fork design.
* **Simulation before printing** found the fork-reach problem in v1 (section 1).

## 8. Known limitations (honest list for judges)
* Official 2027 rules, mat, dot-card encoding and rubric were not available when this design was
  made. All dependent parts are parameterised and marked TO FILL.
* Top rack level (~315 mm) is out of reach inside a 300 mm envelope.
* Simulator shows ~10 grazing contacts per run with the **estimated** aisle width. Must be checked
  on the real field (T-F2).
