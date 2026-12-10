# Step 3 – Strategy comparison and choice

> The official point values aren't available yet (see `01_rules_summary.md`), so scores here
> use the **placeholder model** in `config/scoring.yaml`: 1 point per task, built from hypotheses
> H1–H5. The **ranking** of the strategies doesn't depend on the point values, because every
> strategy attempts the same tasks. The exact expected score does. When the Game Rules are read,
> enter the real points and run `python3 tools/score_calc.py`.

## The three candidates

### A – Dead reckoning with scripted routes
Wheel odometry only. Each card result selects one pre-recorded sequence of "drive X mm, steer Y°,
lift to Z".
* **+** Fastest to build (≈ 2 weeks). Very little vision code.
* **–** Error builds up with distance: ~2–3 % of travel, i.e., 30–60 mm after 2 m. That is far outside
  the ±7.5 mm lateral / ±2.5 mm vertical window needed to enter the pallet tunnel. Wheel slip under
  load makes it worse. It can't react to cones.

### B – Odometry + IMU globally, vision servoing locally (CHOSEN)
* **Global:** encoder odometry fused with the BNO085 IMU yaw (complementary filter) moves the robot
  between named nodes of a field graph (`config/field.yaml`). A* re-plans when a cone blocks an edge.
* **Re-localisation:** at every node the camera and ToF sensors **reset the pose** against features
  whose position is known: the red shelf lip (gives height and yaw), the box face (gives lateral
  offset), the field walls (ToF gives distance). Error therefore never builds up beyond one leg of
  the route, ≈ 1–1.5 m.
* **Local:** the last 250 mm before a box is **closed-loop visual servoing**. Steering follows the
  box centroid, speed follows the ToF distance, and lift height is set from the shelf-lip row in
  the image plus the known shelf height.
* **+** Uses the Pi 5's strengths: OpenCV at 30–60 fps on 640×480. Everything is in Python on one
  computer, with a Pico handling the real-time I/O. The parts fit in the budget.
* **–** Needs careful HSV calibration and a few weeks of tuning on a real field.

### C – 2D LiDAR SLAM (e.g., RPLIDAR C1) + global map localisation
* **+** Best global pose (±20 mm), most robust to wheel slip, and cone avoidance is easy.
* **–** A ~$70–100 sensor, +110 g, and it must sit **above** the 300 mm envelope or below the racks'
  shelf level to see past the lift mast. The racks are open frames, so the scan sees only thin legs,
  which makes ICP matching unreliable. The 10 mm pallet window still needs **local vision servoing
  anyway**. It adds ~1 month of software for +1 percentage point of expected score.

## Expected score (placeholder model)

Output of `python3 tools/score_calc.py`, with the per-task success probabilities written in
`config/scoring.yaml` (engineering estimates):

| Strategy | Expected | Max | Share |
|---|---|---|---|
| A – dead reckoning | 5.1 | 11 | **46 %** |
| **B – odometry + IMU + vision servoing** | **8.6** | 11 | **78 %** |
| C – LiDAR SLAM | 8.7 | 11 | 79 % |

## Decision: **Strategy B**

1. It reaches ~the same expected score as C (difference within the estimation error) at **lower
   cost, weight and risk**. The pallet-entry precision that decides the score comes from **local**
   vision servoing, which B and C both need.
2. It needs **no extra sensor tower** to fit the 300 × 200 × 300 mm envelope.
3. The software design (node graph + re-localisation) still lets the team add a LiDAR later, if
   the official rules turn out to need long open-field drives.

**Run plan (default sequence, `config/mission_sequence.yaml`):**
1. Wait for the start button → read the dot card(s) at the start area (≈ 3 s).
2. For each task, nearest first (greedy order, re-sorted after every delivery): drive to the bay
   node → align → set fork height → insert → lift 15 mm → reverse out → drive to the destination
   → place → reverse out.
3. Leave level-3 tasks for last (they are skipped unless the lift's second stage is fitted and the
   rules allow it).
4. With ≥ 20 s left (or after the last task), park.

**Time budget per pick-and-place cycle:** travel 2 × 1.2 m at 0.4 m/s = 6 s, alignment 4 s,
lift 2 × 2 s, insert/withdraw 4 s, turning 6 s → **≈ 24 s**. With a 180 s limit (if it applies),
that is room for 6 cycles + card reading + parking.
