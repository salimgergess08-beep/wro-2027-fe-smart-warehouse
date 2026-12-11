# Step 2 – Game mat analysis (official 2027 mat)

Sources: **GaR** = Game Rules v2, **MAT** = official Game Mat PDF (one page, 6695 × 6480 pt, scale
0.354 px/mm when rendered at 9 dpi), **DC** = Dot Cards PDF. All numbers are in
[`config/field.yaml`](../config/field.yaml). Each one is tagged `[GaR p.N]` (printed in the rules),
`[MAT]` (measured on the mat PDF, ±5 mm) or `[ours]` (our own choice).

## 1. Coordinate frame and layout

The **x** axis runs across the rack rows, from the **A-side wall** (Order List Areas 1–3, Aisle 1,
the "A" floor letter) at x = 0 to the **C-side wall** at x = 2286. The **y** axis runs along the rows,
from the far wall at y = 0 to the **workbench wall** at y = 2362. Heading 0° points along +x and 90° along +y.

```
 y=2362 +----------------------- workbench wall --------------------------------+
        | [1][2][3]         ######## WORKBENCH 720x120 ########       [4][5][6]  |  order areas y≈2227
        |                   :      Workbench Zone (dashed)      :                |
 y=1911 |[A]=start/park     :...................................:  start/park[C]|  charging stations
        |                                                                        |
 y=1640 |  - - - - - - - - - - corridor (robot lane, ours) - - - - - - - - - - - |
 y=1360 |  - - - - - - - - Storage Zone line - - - - - - - - - - - - - - - - - - -|
        |    ¦c¦      | 1 |   ¦c¦   | 4 |   ¦c¦   | 7 |     ¦c¦                  |  c = cone squares y=1318
        |  Aisle 1    | 2 | Aisle 2 | 5 | Aisle 3 | 8 |  Aisle 4                 |  units 320 mm, middle level
        |  (563)      | 3 |  (400)  | 6 |  (400)  | 9 |  (563)                   |  225 mm
 y=400  |    ¦c¦             ¦c¦           ¦c¦             ¦c¦                  |  c = cone squares y=443
 y=0    +------------------------------------------------------------------------+
        x=0   363   563 623 683  883   1083 1143 1203 1403 1603 1663 1723 1923        2286
```

| Element | Position (field frame) | Source |
|---|---|---|
| Rack rows 1/2/3 (units 1–3, 4–6, 7–9) | centre x = 623 / 1143 / 1663, y = 400…1360 | GaR p. 8 Fig. 3, p. 15 Fig. 14 |
| Unit centres (workbench end first) | y = 1200 / 880 / 560 | derived (960 mm / 3) |
| Box face (standard placement) | row centre ± 50 mm, middle level top surface 225 mm | GaR p. 9, 11 |
| Aisle travel lines 1–4 | x = 363 / 883 / 1403 / 1923 | ours = 200 mm from the rack front; the outer-aisle cone squares are printed on this line [MAT] |
| Cone squares | on every travel line at y = 1318 and y = 443 | MAT |
| Workbench | x = 783…1503, y = 2242…2362, top 45 mm | GaR p. 10, MAT |
| Charging stations A / C | pad centre (155, 1911) / (2131, 1911), ≈127 × 155 mm | GaR p. 12 Fig. 9 (400 mm + 100 mm), MAT |
| Order List Areas 1–6 | x = 226, 375, 536 / 1764, 1919, 2080; y = 2227 | GaR p. 14 Fig. 13, MAT |
| Workbench Zone | ≈ x 650…1636, y 1916…2362 | MAT (est. ±20 mm) |
| Storage Zone | y < ≈1360 (dashed line at the rack ends) | GaR p. 14 Fig. 12, MAT (est.) |

**The robot does not use floor graphics (GaR p. 4–5: they are decoration).** It localises from
walls (side ToF), rack fronts, boxes (camera), the workbench (camera and ToF) and the IMU heading.

## 2. Key geometric facts that drive the design
1. **Inner aisles are 400 mm wide**, and every box is reached by facing a rack from an aisle. A robot
   that must **turn 90° inside an aisle** needs a swept radius below 200 mm. This rules out car-like
   steering, which would need a multi-point turn of about 60 cm, and leads to a **differential drive
   turning on the spot** with every point (fork and carried box included) within **R ≤ 175 mm** of the
   wheel axis. That leaves 25 mm of clearance on each side.
2. **The box face is 210 mm from the aisle centre.** With the fork tip 170 mm from the turning centre,
   the tip stops 40 mm from the face. Inserting 75 mm under the box moves the body front (at +70 mm)
   to 15 mm from the rack front, so the robot never touches the rack.
3. **Only two heights matter:** the middle rack level at 225 mm and the workbench at 45 mm
   (GaR p. 17, p. 25). The bottom and top levels are never used.
4. **Blocked aisles come in only two layouts, {2, 4} or {3, 1}** (GaR p. 22). It is therefore enough
   to see whether there are cones in aisle 2 or in aisle 3. Both aisles are visible from one pose,
   `cone_look`, at (1143, 1880), facing the racks.
5. **Service plan per layout.** Each open inner aisle gives access to two rows:

| Blocked aisles | Row 1 (units 1–3) | Row 2 (4–6) | Row 3 (7–9) |
|---|---|---|---|
| {2, 4} | aisle 1, heading 0° | aisle 3, heading 180° | aisle 3, heading 0° |
| {3, 1} | aisle 2, heading 180° | aisle 2, heading 0° | aisle 4, heading 180° |

6. **The start station is random (A or C).** We always place the robot with its rear bumper against
   the side wall, facing into the field (A: heading 0°, C: heading 180°). Its left ToF then sees the
   workbench wall at about 331 mm at A, or the far wall at about 1791 mm (or out of range) at C. The
   right ToF sees the opposite. The robot works out its station by itself, so nothing is entered
   after randomisation (GR 6.14). Because the robot is larger than the 127 × 155 pad, it covers the
   whole pad, as GaR p. 12 requires.

## 3. Dot cards (DC p. 1, 3; GaR p. 18)
* There are nine portrait cards, 120 × 80 mm. The number of dots (1–9) is the rack-unit number, and
  the patterns are die faces on a 3 × 3 grid. They were checked against the PDF and stored in
  `config/dot_cards.yaml`: 1 = centre; 2 and 3 = the anti-diagonal; 4 = corners; 5 = corners + centre;
  6 = two columns; 7 = 6 + centre; 8 = all but the centre; 9 = all.
* **We decode by counting the dots.** A count does not change when the card is turned 180° and does
  not depend on exact grid snapping. The pattern match then acts as a confidence check: if the
  pattern does not match the count, the robot re-reads with a closer or high-resolution frame.
* In Mission 1, five cards lie in areas 1–5 and area 6 is empty. Reading area 6 as empty is a
  self-test. Cards 1–3 are read from `read_A` and cards 4–5 from `read_C`. Each card is about 300 mm
  in front of the camera, with a high-resolution still at 2304 × 1296 (one dot ≈ 25 px).
* **Unit → slot:** row = ⌈u/3⌉. Position in the row = (u−1) mod 3, counted from the workbench end.

## 4. Mission flow on the mat (Advanced)

**Mission 1 – Route Replanning (GaR p. 21–24).** Detect the start station → read cards 1–3 → cross
the field along y ≈ 1880 and stop at `cone_look` → decide between the {2, 4} and {3, 1} layouts →
read cards 4–5 → serve the 5 requested units. Units are grouped by the aisle that serves them, the
nearest group first. Each unit is one trip: aisle → unit → turn → pick → back out → corridor →
workbench slot → place. The robot then parks at the nearer station (any overlap counts).

**Mission 2 – Product Classification (GaR p. 25–29).** Detect the start station → stand in front of
the workbench and classify the product in each of the 4 boxes from above (camera at 400 mm) → look
for cones → plan: block → row 1, cylinder → row 2, pyramid → row 3, each into an unoccupied unit.
The robot checks occupancy with the camera when it faces a unit, and the empty boxes on the racks
must stay where they are. It picks each box from the workbench, places it on the middle level of a
free unit in the right row, and then parks.

## 5. Hardest parts (ranked) and how we handle them
| # | Difficulty | Why it is hard | Mitigation |
|---|---|---|---|
| 1 | **Fork alignment into the 55 mm tunnel** (40 mm tine, ±7.5 mm) | odometry error after 2 m is about 20–30 mm | Visual servo on the box face (lateral error to ±3 mm), a final square-up turn in place, and lateral correction by turn–drive–turn on the spot (a differential drive makes this exact) |
| 2 | **Turning in the 400 mm aisles** | 25 mm clearance on each side | Side ToF centring (rack board fronts at 135 mm), all swept points within R ≤ 175 mm, and turns only on `travel_x` |
| 3 | **Never entering a blocked aisle** | a wrong decision ends the run (GaR p. 23) | Only 2 layouts, so the decision is binary; both aisles are checked for consistency; with low confidence the robot moves 300 mm closer and looks again |
| 4 | **Product classification from above** | silver parts with small 40 × 40 × 30 shapes and box walls | Camera at 400 mm, a fixed exposure, silhouette features; tested on synthetic images, real-image calibration listed under Next steps |
| 5 | **Time: 5 boxes in 180 s** | each trip is about 25 s | 500 mm/s cruise, trips sorted by aisle, and a time check before every trip (park reserve 15 s) |
| 6 | **Free units in Mission 2** | which unit holds the empty box is random | Look before inserting; the second free unit of the row is the fallback |
