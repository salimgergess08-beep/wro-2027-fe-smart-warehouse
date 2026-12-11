# Step 3 – Strategy comparison and choice (Advanced, official scoring)

Point values come from GaR p. 24 (Mission 1) and p. 29 (Mission 2). Without the Surprise Rule each
mission is worth **100 points**; the Surprise Rule adds up to 50 more, but it is unknown until the
event and is therefore left out of the expectations. The estimates and the calculation are in
[`config/scoring.yaml`](../config/scoring.yaml) and [`tools/score_calc.py`](../tools/score_calc.py).
Run `python3 tools/score_calc.py` to regenerate the table below.

## 1. Where the points are
| Mission 1 (max 100 + 50) | pts | Mission 2 (max 100 + 50) | pts |
|---|---|---|---|
| 5 boxes completely on the workbench | **50** | 4 boxes completely on the correct row/level | **60** |
| 5 requested boxes removed | 15 | 3 empty rack boxes untouched | 9 |
| ≥1 box in the Workbench Zone + ≥1 outside the Storage Zone | 20 | ≥1 box outside the Workbench Zone + ≥1 in the Storage Zone | 20 |
| 4 unrequested boxes untouched | 4 | Parked | 10 |
| Parked | 10 | Leave start | 1 |
| Leave start | 1 | | |

**Conclusions.**
1. **The first delivered box is worth the most.** In Mission 1 the first box earns 3 + 10 + 20 + 4,
   which with parking makes **47 of the 100 points**. In Mission 2 the first box earns
   15 + 20 + 9 = 44. Reliability on the first box therefore matters more than speed.
2. **A route mistake is the catastrophic failure**, because entering a blocked aisle or knocking a
   cone over ends the run (GaR p. 23, 28). The aisle decision must be close to certain.
3. **Parking (10 points) needs about 10 s.** The robot keeps a time reserve and always parks.

## 2. Strategies compared
| | **A – Odometry + ToF only** | **B – Differential drive + vision servo (chosen)** | **C – LiDAR SLAM + vision** |
|---|---|---|---|
| Localisation | encoders + IMU, wall ToF | encoders + IMU, relocalised from boxes, workbench and walls (camera + 3 ToF) | 2-D LiDAR scan matching against the known field + IMU |
| Fork alignment | open loop from odometry | **visual servo on the box face** (±3 mm), then a turn-in-place square-up | the same as B |
| Aisle blocking | front ToF at the aisle mouth (short range) | **camera** sees the cones in aisles 2 and 3 from one pose (two possible layouts) | LiDAR + camera |
| Products | camera | camera (mast at 400 mm, top view) | camera |
| Extra cost | – | – (the camera is needed anyway) | + about $80 (RPLIDAR C1) + CPU load |
| Main risk | 20–30 mm drift → missed tunnels | lighting (fixed exposure + HSV calibration) | open shelves give a sparse, height-dependent scan; integration time |
| E[M1] | 36.8 | **75.7** | 77.1 |
| E[M2] | 37.5 | **74.3** | 76.6 |
| **E[M1+M2] (of 200)** | 74.4 (37 %) | **150.1 (75 %)** | 153.7 (77 %) |

### Why B over C
C's expected score is about 3 points higher. That gain is within the error of these engineering
estimates, and C costs $80 more, adds a sensor that sees open shelf frames poorly, and needs more
development time. **B also leaves an upgrade path:** the chassis has a mount point for a LiDAR, so C
can be added after B works. A is not competitive, because its open-loop forks miss the 55 mm tunnel
too often.

### Where B's numbers come from
* pick 0.85: the tine is 40 mm wide and the tunnel 55 mm, so the tolerance is ±7.5 mm. The vision
  servo reaches ±3 mm in the simulator; a second try is allowed. Real-world lighting is the main risk.
* in_time: the timeline below gives about 26 s per trip. The fifth Mission 1 trip has about a 70 %
  chance of fitting into 180 s.
* route 0.95: a binary decision from about 600 mm with large orange 120 mm cones. The remaining
  risk is touching a cone at an aisle mouth.

## 3. Chosen strategy B – run plans

**Mission 1 timeline (target):**
| t (s) | action |
|---|---|
| 0–2 | side ToF → station A or C; IMU heading set |
| 2–10 | read the near card group (high-res still, 5-frame vote) |
| 10–16 | drive to `cone_look`, choose layout {2,4} or {3,1} |
| 16–22 | read the far card group; area 6 must read empty (self-test) |
| 22–152 | 5 trips of about 26 s each: corridor → aisle → unit → turn → servo → pick → back out → corridor → workbench slot → place |
| ≤ 165 | **time check before each trip:** start a trip only if `time_left > trip_estimate + 15 s` |
| last 10 s | park at the nearer station (any overlap scores) |

**Trip ordering:** units are grouped by the aisle that serves them, the nearest aisle first, and
within an aisle the unit nearest the workbench first. Workbench slots are filled from the centre
outwards (1143, then 1003 and 1283, …), so the first box always lands well inside the Workbench Zone.

**Mission 2 plan:** classify all 4 products from in front of the workbench (camera votes over 5
frames per box). Then do the boxes in an order that minimises driving (row 1 first if the robot
started at A). For each box the robot drives to the row's first candidate unit and faces it. If the
camera sees a box there, the unit is occupied and the robot tries the next unit, then places. When a
product cannot be classified, it is placed in the row with the most free units, and the box at least
scores the upright points.

## 4. Risk register (B)
| Risk | Effect | Mitigation |
|---|---|---|
| A cone is touched at an aisle mouth | run over | turns are allowed only on `travel_x`, cones are blocked in the graph, and the open-aisle entry is checked by the camera |
| Lighting at the venue | box, cone or card colours drift | fixed exposure and white balance, `tools/calibrate_hsv.py` during practice time |
| Lift step loss | box not seated | the box-seated microswitch is checked after the lift; retry once |
| Pi crash | robot runs away | the Pico stops the motors 250 ms after the last command; the hardware e-stop cuts motor power |
| Low battery | slower drive | INA219 check at boot, warning beeps |
