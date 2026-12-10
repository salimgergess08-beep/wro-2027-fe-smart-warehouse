# Step 1 – Rules summary (WRO 2027 Future Engineers "Smart Warehouse", age group 18–23)

> **Read this first: source status (10 Dec 2026)**
>
> The work session that produced this repository could **not** download any document from
> `wro-association.org` or `link.wro-association.org`: the cloud environment's network policy
> blocks both hosts. Download and WebFetch both failed (HTTP 403 at the proxy, DNS `ENOTFOUND`).
> Rather than copy rules from unofficial mirrors or from memory and present them as 2027 rules,
> this file separates three levels of confidence:
>
> | Tag | Meaning |
> |---|---|
> | **[VERIFIED]** | Measured or read from an official 2027 source this session could reach: the WRO/HP Robots game-object repo `ppatlux/wro-fe-smart-warehouse` v1.0.2 (STL files + assembly manual PDF, 5 pages). |
> | **[PRIOR-SEASON]** | A Future Engineers rule from earlier seasons (2022–2026), quoted from memory. It is very likely, but **not confirmed**, to carry over to 2027. Check every one against the 2027 General Rules. |
> | **[TO FILL]** | Only in the 2027 PDFs. Left blank on purpose: **nothing here is invented**. |
>
> To finish this file, run `tools/fetch_official_docs.sh` on any normal internet connection. It
> downloads the 5 PDFs into `docs/official/` and extracts their text with page markers, so each
> [TO FILL] row can be completed with a page citation `(GR p. N)` / `(GaR p. N)`.

Abbreviations used for citations: **GR** = General Rules PDF, **GaR** = Game Rules PDF,
**MAT** = Game Mat PDF, **DC** = Dot Cards PDF, **RUB** = Documentation Rubric PDF,
**MAN** = HP Robots *Smart Warehouse set – Assembly Manual* v1.0 (11/2026), **STL** = official STL files.

---

## 1. Age group and team

| Item | Value | Confidence / source |
|---|---|---|
| Age group | You gave **18–23**. Future Engineers has historically been one age group of **14–22** (team members' ages in the competition year). | You (18–23); [PRIOR-SEASON] 14–22. **Confirm in GR**, because 2027 may have changed it. |
| Team size | 2–3 students + 1 coach (coach is an adult) | [PRIOR-SEASON] |
| Coach role | Coach may not touch the robot or help during the competition | [PRIOR-SEASON] |

## 2. Robot size and hardware limits

| Item | Value | Confidence / source |
|---|---|---|
| Max size at start | **300 mm (L) × 200 mm (W) × 300 mm (H)** | [PRIOR-SEASON]. The 2027 value could differ because of the shelves: **confirm in GR**. |
| May the robot grow after the start (e.g., a lift mast extending)? | Unknown | [TO FILL]. This is critical for the top shelf at ≈315 mm (see §4). |
| Max weight | **1.5 kg** | [PRIOR-SEASON] |
| Vehicle type | 4-wheeled car-like vehicle, one **driving axle** and a **steering actuator**. Differential (tank) steering is **not** allowed. | [PRIOR-SEASON] |
| Drive motors | Drive motors on the driving axle only. Extra motors for non-driving functions (e.g., a lift) have historically been allowed. | [PRIOR-SEASON]. **Confirm for the lift.** |
| Controllers / sensors | Any controller, any sensors and any brand of parts | [PRIOR-SEASON] |
| Wireless | No wireless communication during runs (Wi-Fi/Bluetooth off or not used) | [PRIOR-SEASON] |
| Power-on / start | One main power switch plus one start button. After power-on the robot waits; the run begins when the start button is pressed. | [PRIOR-SEASON] |
| Autonomy | Fully autonomous; no remote control | [PRIOR-SEASON] |
| Changes during the competition | Software and hardware may be changed between rounds, but not during a run | [PRIOR-SEASON] |

**Design consequence (applied in Step 4):** the robot is built to 290 × 190 × 295 mm and
< 1.4 kg, with margin under the prior-season limits. Every limit lives in `config/robot.yaml`, so
the team can re-check it in one place.

## 3. Engineering documentation requirements

| Item | Value | Confidence |
|---|---|---|
| Public GitHub repository with code, CAD, photos, video links and a README | Required | [PRIOR-SEASON] |
| Videos (robot driving each challenge) | Required, as YouTube links in the repo | [PRIOR-SEASON] |
| Documentation is scored and counts toward ranking | Yes, scored with the Documentation Rubric | [PRIOR-SEASON]; exact weight [TO FILL] (RUB / GR) |
| Rubric criteria and points | – | [TO FILL] (RUB). `docs/06_engineering_documentation.md` follows the criteria headings used in recent seasons. |

## 4. The field and game objects

### 4.1 Verified from the official game-object kit (STL + MAN)

| Object | Qty | Size (measured from STL) | Notes |
|---|---|---|---|
| **Rack** (shelving unit) | 3 | ≈ 900 mm long (3 bays × 2 shelf tiles × 150 mm) + 15 mm side frames, **120 mm deep**, **≈315 mm tall** | MAN p. 2. Each rack: 18 shelf tiles (150 × 120 × 15 mm), 2 × "side up" (180 mm tall), 2 × "side down" (135 mm), 2 × "mid up", 2 × "mid down". |
| Rack shelf levels | 3 per rack | Shelf **top surfaces ≈ 135 mm, ≈ 225 mm, ≈ 315 mm** above the mat. Clear height between levels ≈ 75 mm. | Derived from the dowel-hole centres in the side frames (side-down hole at y = 128.9 mm; side-up holes at 83.9 and 173.9 mm; frames stack 135 + 180 mm). Lowest level ≈ 135 mm; the open frame below it is floor clearance (no shelf). **Measure on the real field.** |
| **Workbench** | 1 | 4 shelf tiles (120 × 168.7 mm) → ≈ 675 mm long, 120 mm deep, **top ≈ 45 mm** high | MAN p. 3. Low table. In the renders a box with an object in it sits on it. |
| **Box** (green crate) | 9 | 100 × 80 × 39.8 mm body; on 2 leg strips → **≈ 50 mm total height** | MAN p. 4. Changelog v1.0.1: "boxes on racks shown with the **narrow side facing the aisle**". |
| Box legs | 18 (2/box) | 100 × 12.5 mm strips: 2 mm base bar, 8 mm blocks, 5 mm pegs into the box | Box bottom sits **10 mm** above the shelf. Between the two leg strips there is a **55 mm wide × 10 mm high × 100 mm deep tunnel** that opens on the narrow (80 mm) face, i.e., toward the aisle. **That is a forklift pallet.** |
| **Maintenance cone** | 4 | Ø 85 mm base, 120 mm tall, orange/white | Shown in the aisles between racks: obstacles / blocked aisles. |
| **Cube** ("rectangular block") | 2 | 40 × 40 × 30 mm | White/light grey in the renders |
| **Cylinder** | 2 | Ø 40 × 30 mm | |
| **Pyramid** | 2 | 40 × 40 base × 30 mm | |
| Dowels | 98 × 35 mm, 62 × 50 mm, Ø 8 mm | – | Assembly only |

Field mat text visible in the official render (MAN p. 1 and `images/Cam_3_Side.png`):
**"STORAGE ZONE"** (twice, along two sides), **"WORKBENCH ZONE"**, a central logo, **yellow vehicle-style
icons in two corners** (likely start/parking/charging areas), and a **numbered grid (1–6)** along one
edge (likely coordinates). Exact dimensions, colours and zone boundaries: [TO FILL] (MAT).

### 4.2 Still [TO FILL] from GaR / MAT / DC

| Item | Value | Citation |
|---|---|---|
| Mat / table dimensions, wall height | | (GaR p. __ / MAT) |
| Zone list, sizes, colours (Storage, Workbench, Start/Parking, …) | | (MAT) |
| Rack and workbench positions (fixed or randomised?) | | (GaR p. __) |
| Initial box placement and randomisation | | (GaR p. __) |
| Role of cube / cylinder / pyramid | | (GaR p. __) |
| Role and randomisation of the 4 cones | | (GaR p. __) |
| Dot cards: count, size, encoding, placement, when they are drawn | | (DC; GaR p. __) |

## 5. Missions and scoring – [TO FILL]

The mission list and point values are only in GaR. The table below is a **template** for the team
to fill in. `tools/score_calc.py` reads the same table from `config/scoring.yaml`, so the strategy
numbers in Step 3 update automatically once real values are entered.

| # | Mission (official name) | Exact success condition | Points | Citation |
|---|---|---|---|---|
| 1 | | | | (GaR p. __) |
| 2 | | | | |
| 3 | | | | |
| … | | | | |
| | **Penalties** (touching racks, moving cones, leaving the field, …) | | | |
| | **Run time limit** (prior seasons: 3 min) | | | [PRIOR-SEASON] / (GaR p. __) |
| | **Max score** | | | |
| | **Tie-break** (prior seasons: time) | | | |

### Working hypothesis (used only to shape the software; replace as soon as GaR is available)

These are inferences from the official objects, **not rules**:

* **H1.** Boxes stand on racks (and on the workbench) on pallet legs whose tunnel faces the aisle →
  the robot is expected to **pick up and move boxes like a forklift**.
* **H2.** Dot cards encode **which box / rack / bay / level** to serve, or **where to deliver**.
  They are read with the camera at the start or at fixed card positions.
* **H3.** Cube, cylinder and pyramid are **items to identify, or sort into boxes** (one rendered
  box on the workbench contains a cube).
* **H4.** Cones block an aisle, so the route must be re-planned around them.
* **H5.** The run ends by **parking** in a marked area (the yellow corner icons).

The software in `src/wro_fe/missions/` is therefore built from **reusable primitives** (read cards,
drive to a rack bay, align, pick a box at a level, place a box, detect an object's shape, avoid
cones, park). Mapping the official missions onto these primitives is a config/sequence change,
not a rewrite.
