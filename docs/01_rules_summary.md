# Step 1 – Rules summary: WRO 2027 Future Engineers "Smart Warehouse", **Advanced age group (18–23)**

**Sources (all official, downloaded 11 Dec 2026 into [`docs/official/`](official/), with text
extracts):**
* **GR** = *WRO 2027 Future Engineers General Rules* (27 p.)
* **GaR** = *WRO 2027 Future Engineers Game Rules*, version 2 November 2026 (32 p.)
* **MAT** = Game Mat PDF (1 p.)
* **DC** = Dot Cards PDF (6 p.)
* **RUB** = Documentation Rubric PDF (3 p.)
* plus the official 3D object kit `ppatlux/wro-fe-smart-warehouse` v1.0.2 (STL measurements)

Citations: (GR p. N, §x.y). The first version of this file was written without the PDFs (blocked
network). Every assumption from that version has now been checked; the differences are listed in §8.

## 1. Age group and competition structure
| Item | Rule | Source |
|---|---|---|
| Age groups | **Senior 14–19** (birth years 2008–2013); **Advanced 18–23** (birth years 2004–2009). One age group per season. | GaR p. 5 §1.5 |
| Advanced components | **Mission 1 – Route Replanning** 150 pts (30 %), **Mission 2 – Product Classification** 150 pts (30 %), **Secret Mission** 100 pts (20 %), **Engineering Documentation** 100 pts (20 %); total 500 | GaR p. 29 §4.3; GR p. 15 §8 |
| Ranking | Best official run of M1 and of M2 plus the best banked Secret Mission attempt; tie-breaks: Secret Mission score, then its time, then M2, M1, documentation… | GR p. 19 §11.3–11.4 |
| Secret Mission | Announced at the event; **180 min** of preparation, practice and banked attempts | GR p. 14–15 §8 |
| Run duration | **3 minutes** max per official run. A run also ends when a team member says "STOP!" | GR p. 18 §10.1–10.3 |
| Repairs | Taking the robot out to repair = **score of the run ÷ 2**; the timer keeps running | GR p. 18–19 §10.12; GaR scoring tables |
| Surprise Rule | Each mission has a Surprise Rule worth **50 of the 150 points**, announced at the event | GaR p. 24, 29 |
| Practice attempts | max 5 min each; wired or local wireless allowed during **practice only**, no internet | GR p. 16 §9.10–9.11 |

## 2. Robot technical rules
| Item | Rule | Source |
|---|---|---|
| Platform / parts | Any platform, material, controllers, computers, sensors, motors (**any type and number**), languages, AI | GR p. 7 §5.1–5.4 |
| Size before start | **≤ 50 cm × 50 cm × 50 cm** (incl. cables) | GR p. 8 §5.6 |
| Size after start | **May extend / unfold** | GR p. 8 §5.7 |
| Weight | **≤ 6.0 kg** | GR p. 8 §5.8 |
| Single robot | One self-contained robot; must not bridge/span the field; no flying; one competition robot, spare parts allowed but not a second robot | GR p. 8 §5.9–5.13 |
| Power | Onboard only; any battery type, safely installed; wiring protected against shorts | GR p. 8 §5.15–5.19 |
| Safety | No sharp edges; must not damage the mat or objects (damage → **disqualification**) | GR p. 8–9 §5.20–5.25 |
| Autonomy | Fully autonomous; all processing onboard; **no communication with anything outside the robot**; onboard links **wired only** (no wireless between onboard parts) during runs | GR p. 9 §6.1–6.8 |
| Start | Switched off from quarantine → **single power switch** → waiting state → judge's signal → **single physical Start button** starts the mission directly (no menus) | GR p. 10 §6.9–6.13 |
| No information input | Nothing about the randomised setup may be entered after randomisation (incl. button combinations or physical adjustments) | GR p. 10 §6.14; GaR p. 23, 28 |
| **Emergency stop** | **Easily accessible physical stop control** that stops moving mechanisms **without software** | GR p. 10 §6.18 |
| Nothing left on the field | Robot must not deploy markers/beacons | GR p. 10 §6.17 |

There is **no car-like / Ackermann requirement** in 2027 (that was a Future Engineers rule in
earlier seasons). **Differential drive is allowed.**

## 3. Engineering documentation (20 % of the total)
| Item | Rule | Source |
|---|---|---|
| Public GitHub repo | Complete source code + config/model files + setup instructions; README with overview, repo organisation, module ↔ hardware relationship, build/run instructions, **link to the full documentation** | GR p. 11 §7.5–7.13 |
| Commit history | **≥ 3 meaningful source-code commits on different dates**; competition version identifiable by release/tag | GR p. 11–12 §7.14–7.15 |
| Required content | approach, mechanics, object handling, electrical/power/sensors, software, navigation/localisation/route planning, environment & object detection, classification, strategy, integration, **testing methods and results**, failures and improvements, external resources | GR p. 12 §7.16 |
| Photos / video | Team photo; robot front/rear/both sides/top/bottom; diagrams; **≥ 1 video per mission, ≥ 30 s autonomous** | GR p. 12 §7.17–7.18 |
| **AI disclosure** | Document significant AI-tool use: tools, purposes, what was supported, how outputs were verified | GR p. 12–13 §7.21–7.23 |
| Deadline | International: repo link **20 days** before the event; later changes may be ignored | GR p. 13 §7.25–7.26 |
| Scoring | 5 equally weighted criteria: **(1) Mechanical design, mobility and manipulation; (2) Power, electronics and sensor architecture; (3) Software architecture, autonomous navigation and perception; (4) Systems integration, testing and engineering decisions; (5) Reproducibility, documentation and repository quality.** Each is scored A = 20, B = 15, C = 10 or D = 0. | GR p. 13 §7.29–7.31, p. 20 App. A; RUB p. 1–3 |

## 4. The field
| Item | Value | Source |
|---|---|---|
| Playing area | **2362 mm × 2286 mm**, white border walls **100 mm** high (= two RoboMission tables) | GaR p. 7 §2.2, App. A |
| Navigation aids | **No lines or floor markers for navigation**; mat graphics are decorative; navigate by walls, racks, aisles, landmarks | GaR p. 4–5 §1.3 |
| Rack rows | 3 parallel rows, each = **3 rack units side by side, 960 mm long**, 120 mm deep; units are black with **red front/back (#CE4A4A)**; taped down, must not be moved | GaR p. 8–10 §2.4–2.5, Fig. 4–5 |
| Rack unit | 300 mm inside width (330 with uprights); levels at **135, 225, 315 mm** (top surfaces); clear heights 120/75/75 mm | GaR p. 9 Fig. 4 |
| Layout (Fig. 3) | Across the field: wall – **563** – row – **400** – row – **400** – row – **563** – wall; rows end **400 mm** from the wall opposite the workbench | GaR p. 8 Fig. 3 |
| Rack-unit numbering | Units **1–3, 4–6, 7–9** = the three rows, unit 1/4/7 at the workbench end | GaR p. 15 Fig. 14 |
| Aisles | **Aisle 1–4** from left to right: 1 = outer (563), 2 and 3 = between rows (400), 4 = outer (563) | GaR p. 21 Fig. 19 |
| Workbench | **720 × 120 × 45 mm**, black, fixed, against the wall opposite the racks' far end | GaR p. 10 §2.6; MAT |
| Charging stations | Two flat yellow graphics on the two side walls near the workbench end (400 mm from the workbench wall, Fig. 9). Start = robot covers as much yellow as possible. **Parked = any overlap of the vertical projection with the yellow area.** | GaR p. 12–13 §2.8 |
| Workbench Zone | Dashed blue line around the workbench | GaR p. 13 §2.9 |
| Storage Zone | Area with the racks, bounded by a dashed blue line | GaR p. 14 §2.10 |
| Order List Areas | **Six 120 × 80 mm areas**, numbered 1–6, three on each side of the workbench | GaR p. 14 §2.11 |

## 5. Game objects
| Object | Size / colour | Qty | Source |
|---|---|---|---|
| Open box | **100 × 80 × 50 mm**, green **#00D072**, ~63 g; legs leave a **55 × 10 mm** tunnel (STL) | max 9 | GaR p. 10–11 §2.7, p. 32 |
| Standard rack placement | Upright, **centred** on the level (110 mm free each side), **10 mm** gap to front and rear edges, so the 80 mm face points into the aisle | – | GaR p. 11–12 §2.7.1, Fig. 8 |
| Maintenance cone | 120 mm high, base **85 × 85 mm**, orange **#FFBD3B** with 2 white stripes, ~47 g | 4 | GaR p. 21–22, p. 32 |
| Products | Cylinder (~13 g), pyramid (~8 g), rectangular block (~16 g); silver **#E6E6E6**; 2 of each | 6 | GaR p. 25, p. 32 |
| Dot cards | **120 × 80 mm**, white card, **1–9 black dots in die-style patterns on a 3 × 3 grid; the dot count = rack-unit number** | 9 | GaR p. 18 Fig. 16; DC p. 1–6 |

## 6. Advanced Mission 1 – Route Replanning (GaR p. 21–24 §4.1)
**Setup:** one empty box on the **middle level (225 mm)** of **every** rack unit (9 boxes). Five dot
cards are drawn and placed face-up in **Order List Areas 1–5** (area 6 empty). **Two aisles are blocked
with 2 cones each:** either **{2, 4}** or **{3, 1}** (so every row stays reachable from one side). The
**start charging station (left/right) is random**.

**Robot must:** go to the order list → read it → detect the blocked aisles → plan around them →
retrieve **only** the 5 requested boxes → place them on the workbench → park at either station.
It must **not enter a blocked aisle** (outer aisles 1/4 included), **not interact with racks from the
blocked side**, and not pass over or deliberately move cones. Touching a cone is OK if it stays upright
and in its square. **Entering a blocked aisle, a fallen cone or a cone pushed out of its square ends the run.**

| Scoring – Advanced Mission 1 (GaR p. 24) | Points | Max |
|---|---|---|
| Robot completely leaves the start station | 1 | 1 |
| Requested box removed from a rack | 3 each | 15 |
| Unrequested box stays in place (only if ≥ 1 requested box removed) | 1 each | 4 |
| ≥ 1 requested box completely inside the Workbench Zone | 10 | 10 |
| ≥ 1 requested box completely outside the Storage Zone | 10 | 10 |
| Requested box **completely** on the workbench (upright, released) | 10 each | 50 |
| …partially on the workbench | 5 each | (25) |
| …upright anywhere on the mat | 2 each | (10) |
| Parked at a charging station (if ≥ 1 other point) | 10 | 10 |
| Surprise Rule | – | 50 |
| **Maximum** | | **150** |

## 7. Advanced Mission 2 – Product Classification (GaR p. 25–29 §4.2)
**Setup:** **4 boxes on the workbench** in a row, **80 mm apart**, 10 mm from the front and rear edges
(Box 1–4 from left to right). Each holds **one product** chosen at random from 2 cylinders, 2 pyramids and
2 blocks, so a type may appear 0, 1 or 2 times. **3 empty boxes** sit on middle levels, **one random unit
per row**. Blocked aisles and the start station are randomised as in M1.

**Robot must:** identify each product → take the boxes off the workbench → avoid blocked aisles →
place each box on an **unoccupied middle level** of the correct row: **block → units 1–3, cylinder →
units 4–6, pyramid → units 7–9** → leave the 3 rack boxes in place → park. The product must stay
in the box.

| Scoring – Advanced Mission 2 (GaR p. 29) | Points | Max |
|---|---|---|
| Robot completely leaves the start station | 1 | 1 |
| Empty rack box stays in place (only if ≥ 1 product box is at least partly on the correct row/level) | 3 each | 9 |
| ≥ 1 product box completely outside the Workbench Zone | 10 | 10 |
| ≥ 1 product box completely inside the Storage Zone | 10 | 10 |
| Box **completely** on the correct row and level | 15 each | 60 |
| …partially on the correct row and level | 10 each | (40) |
| …upright anywhere on the mat | 5 each | (20) |
| Parked (if ≥ 1 other point) | 10 | 10 |
| Surprise Rule | – | 50 |
| **Maximum** | | **150** |

## 8. What changed versus the first (offline) version of this file
| First version (assumption) | Official 2027 rule | Impact |
|---|---|---|
| 300 × 200 × 300 mm, 1.5 kg | **500 × 500 × 500 mm, 6 kg, may extend after the start** | Much more freedom: taller camera mast, bigger battery |
| Car-like (Ackermann) steering required | **Any drive**; nothing requires car-like steering | **Robot redesigned to differential drive (turn in place in the 400 mm aisles)**: see Step 4 v3 |
| Top shelf needed? | Boxes are only ever on the **middle level (225 mm)** or the workbench | Lift range 45–246 mm is sufficient |
| Dot-card encoding unknown | **Die faces 1–9 = rack unit** | Decode by dot count (rotation-proof) |
| Field 3000 × 2000 (guess) | **2362 × 2286** with exact layout | `config/field.yaml` now official |
| No e-stop known | **Physical emergency stop required** | Latching e-stop added to BOM and wiring |
| – | **AI-use disclosure required** | Added to the documentation |
