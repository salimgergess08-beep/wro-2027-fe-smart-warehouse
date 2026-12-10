# Step 2 – Game mat analysis: zones, dot-card logic, hardest parts

> Source status: the Game Mat PDF and the Dot Cards PDF could **not** be downloaded in this session
> (see `01_rules_summary.md`). This analysis uses the **official render and assembly manual**
> from the HP Robots / WRO game-object kit (MAN p. 1, `images/Cam_3_Side.png` in
> `ppatlux/wro-fe-smart-warehouse`) plus exact geometry measured from the official STL files.
> Every number that comes from the render rather than from the STL is marked *(est.)*.

## 1. Zones visible on the official render

```
          +------------------------------------------------------------+
          |  [P]                                                  ...  |   [P] = yellow vehicle icon
          |   S   ##########    ##########    ##########               |        (start / parking?)
          |   T   # RACK 1 #    # RACK 2 #    # RACK 3 #       S       |
          |   O   ##########    ##########    ##########       T       |   ## = rack, 900 x 120 mm,
          |   R        ^cone         ^cone         ^cone  ^cone O      |        3 levels
          |   A                                                R       |
          |   G           (central logo, cube/cyl/pyr)         A       |
          |   E                                                G       |
          |                                                    E       |
          | 1..6 grid     ========== WORKBENCH ==========              |
          |                     WORKBENCH ZONE                    [P]  |
          +------------------------------------------------------------+
```

| Zone (render text) | What we see | Likely purpose (hypothesis) |
|---|---|---|
| **STORAGE ZONE** ×2 | Text along the left and right edges, with yellow dashed borders *(est.)* | Rack area and/or delivery lanes for boxes |
| **Racks 1–3** | Three parallel racks, long axis pointing "north–south" in the render; boxes on all levels, narrow side facing the aisle | Pick-up / put-away locations: 3 racks × 3 bays × 3 levels = **27 slots** (each bay is 300 mm wide and can hold 2 boxes → up to 54 box positions) |
| **Aisles** | The gaps between racks *(est. 300–400 mm, render perspective)*. Cones stand at aisle ends. | Driving lanes; cones = "maintenance" blockages |
| **WORKBENCH ZONE** | Low workbench (top ≈ 45 mm) near the front edge, with a box holding a cube | Picking / packing station; where objects are put into boxes, or boxes are delivered |
| **Centre** | WRO / "Future Engineers" logo; cube, cylinder and pyramid placed nearby | Objects to identify / transport |
| **Yellow vehicle icons** (2 corners) | Car / forklift pictogram | Start and/or parking (finish) area |
| **Numbered edge (1–6)** | Grid numbering on one edge | Coordinate system, probably what dot cards refer to |

**Robot software consequence:** the field is modelled in `config/field.yaml` as **named nodes**
(rack bay faces, workbench slots, parking, aisle waypoints) with **x, y, heading**. Every coordinate
is a parameter. The team measures the real mat once (≈ 30 min with a tape measure) and the planner
uses those numbers. No hard-coded geometry is in the Python code.

## 2. Dot-card logic

The official **Dot Cards** PDF is a [TO FILL]. What we can design for safely:

* Cards are printed sheets with **dark dots on a light background**. The name suggests the
  information is in the **count and/or position** of the dots (like dice / domino / braille cells),
  and maybe their **colour**.
* The reader in `src/wro_fe/vision/dot_cards.py` is therefore **encoding-agnostic**:
  1. Find the card: the largest bright, 4-cornered contour. Perspective-warp it to a fixed
     200 × 280 px canvas, so the card can be read from an angle.
  2. Find the dots: adaptive threshold + `SimpleBlobDetector` (circularity > 0.7). Each dot's
     colour is classified in HSV (black / red / green / blue / yellow).
  3. Snap the dots to a **rows × cols grid** (grid size from `config/dot_cards.yaml`).
  4. Output **count**, **bit-matrix**, **per-colour count** and an **orientation-invariant
     key** (the minimum over 4 rotations, if the card can be placed rotated).
  5. Look the key up in a **table in `config/dot_cards.yaml`** that maps pattern → task
     (e.g., `{rack: 2, bay: 3, level: 1}`). The table is empty until the Dot Cards PDF is read.
     Entering it is the only step needed to "teach" the robot the 2027 encoding.
* **Robustness:** read each card over ≥ 5 frames and take a majority vote. If the vote is not
  unanimous, drive 50 mm closer and re-read. Log every card image to `/home/pi/runs/<timestamp>/`
  for after-run debugging.

## 3. The hardest parts, ranked (all derived from the official STL geometry)

1. **Fork entry into the pallet tunnel (vertical tolerance).** The tunnel under each box is only
   **10 mm high**: shelf top to box bottom (2 mm leg base bar + 8 mm blocks). With a **3 mm** fork
   tine, the fork height must be correct to **±3.5 mm**, at shelf heights of ≈135 / 225 / 315 mm.
   *Mitigation:* stepper-driven lift (0.025 mm/microstep, homes on a limit switch at every start). Fork
   height is set **relative to the measured shelf edge**: the camera sees the red shelf lip. The tine
   tip is chamfered to 2 mm, so it self-centres.
2. **Fork entry (lateral tolerance).** The tunnel is **55 mm wide**; the fork tine is **40 mm**, so the
   allowed lateral error is **±7.5 mm**, and the yaw error must be < ~3° over 100 mm depth.
   *Mitigation:* final approach at 0.1 m/s under visual servoing on the box's front face (green
   blob centroid + edges). Front ToF sensor measures the distance to the box.
3. **Height envelope vs. top shelf.** The top shelf surface is at **≈315 mm**, higher than a 300 mm
   robot (prior-season limit). If the 2027 rules don't allow the robot to extend after the start, the
   top level is out of reach for **every** team. The lift is designed for ≤ 240 mm fork height
   (levels 1–2 + workbench), with a bolt-on second stage as an option (Step 4).
4. **Car-like steering in narrow aisles.** Wheelbase 130 mm, max steer 32° → minimum turning radius
   R = L / tan δ ≈ **208 mm** (rear-axle centre). A U-turn needs ≈ 2R + 190 mm ≈ **610 mm**, wider
   than an aisle *(est.)*. → The planner uses **forward-in / reverse-out** manoeuvres (a real
   forklift does the same) and 3-point turns at aisle ends.
5. **Carrying a box changes the robot.** A box adds ~40 g plus contents, moves the centre of mass
   forward and **blocks the front camera's view**. The camera is mounted **above the fork carriage,
   looking over the fork**, and with a box raised it uses the side ToF sensors and odometry.
6. **Cones.** Each cone (Ø 85 mm) can block an aisle end. They are detected by orange HSV + size.
   The graph planner deletes the edge and re-plans.
7. **Lighting.** Competition halls have uneven light. The camera uses manual exposure and white
   balance, fixed at calibration. HSV thresholds live in YAML with a calibration tool
   (`tools/calibrate_hsv.py`).
8. **Lap time.** If GaR has a time limit (prior seasons: 3 min), each pick-and-place cycle must take
   ≤ 25–30 s to serve ~5–6 boxes.
