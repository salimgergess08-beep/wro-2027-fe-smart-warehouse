# How to read this repository

Everyone on the team reads the **main path** (the thick arrows) once, top to bottom. It takes
about 1.5–2 hours. After that, each person goes deeper in their own track: building, software,
or testing.

```mermaid
flowchart TD
    START(["Start here"]) ==> R["1. README.md<br/>what the robot is, status, results<br/>10 min"]
    R ==> D1["2. docs/01_rules_summary.md<br/>the official rules, with page numbers<br/>20 min"]
    D1 ==> D2["3. docs/02_game_mat_analysis.md<br/>the field as coordinates<br/>15 min"]
    D2 ==> D3["4. docs/03_strategy.md<br/>3 strategies, why we chose B<br/>15 min"]
    D3 ==> D4["5. docs/04_robot_design.md<br/>robot concept, parts, wiring<br/>25 min"]
    D4 ==> D5["6. docs/05_software.md<br/>how the missions work<br/>20 min"]
    D5 ==> D6["7. docs/05_test_plan.md<br/>what is tested and what is not<br/>10 min"]
    D6 ==> D7["8. docs/06_engineering_documentation.md<br/>the document the judges score<br/>20 min"]
    D7 ==> NEXT(["README: Next steps<br/>what the team must do"])

    D4 -.-> BUILD
    D5 -.-> SW
    D6 -.-> TEST

    subgraph BUILD["Builder track"]
        B1["docs/bom.csv<br/>parts to order"] --> B2["cad/forklift.scad<br/>cad/assembly_preview.png"]
        B2 --> B3["cad/stl/<br/>parts to 3D-print"]
        B3 --> B4["docs/04_robot_design.md §3<br/>wiring and pin tables"]
    end

    subgraph SW["Programmer track"]
        S1["config/*.yaml<br/>all numbers: field, robot, cards"] --> S2["src/wro_fe/main.py<br/>entry point"]
        S2 --> S3["src/wro_fe/missions/standard.py<br/>Mission 1 and Mission 2"]
        S3 --> S4["src/wro_fe/missions/primitives.py<br/>navigate, pick, place, park"]
        S4 --> S5["src/wro_fe/vision/<br/>cards, cones, boxes, products"]
        S5 --> S6["firmware/pico/main.py<br/>motors, lift, safety"]
        S6 --> S7["tests/ and tools/sim_batch.py<br/>run the simulator"]
    end

    subgraph TEST["Setup and testing track"]
        T1["docs/05_pi_setup.md<br/>install the Pi, autostart"] --> T2["deploy/<br/>setup and competition scripts"]
        T2 --> T3["docs/05_test_plan.md<br/>stages 1-4 on the real robot"]
        T3 --> T4["docs/07_bringup_guide.md + config/pins.yaml<br/>wiring, then tools/hw_check, teleop,<br/>motion_test, field_test"]
    end

    REF["docs/official/<br/>official WRO PDFs<br/>open when a rule is quoted"]
    D1 -.-> REF
```

## The same order as a list
| # | File | Why read it |
|---|---|---|
| 1 | `README.md` | overview, status, results, next steps |
| 2 | `docs/01_rules_summary.md` | what the rules require; every point and penalty |
| 3 | `docs/02_game_mat_analysis.md` | where everything is on the field |
| 4 | `docs/03_strategy.md` | which tasks we do and the expected score |
| 5 | `docs/04_robot_design.md` | how the robot is built, and why |
| 6 | `docs/05_software.md` | how the robot thinks: missions, navigation, vision |
| 7 | `docs/05_test_plan.md` | what has been tested (simulation only) and what is left |
| 8 | `docs/06_engineering_documentation.md` | the official documentation the judges score |
| 9 | `docs/07_bringup_guide.md` | once the robot is built: wiring checklist, flashing, calibration and tests on the map |

**Tips**
* Folders `t-photos/`, `v-photos/`, `video/`, `schemes/` are still empty: the team fills them.
* When a doc says "GR p. 10 §6.18" or "GaR p. 9", the source is in `docs/official/`
  (GR = General Rules, GaR = Game Rules).
* Every number the robot uses lives in `config/`, not in the code; change it there.
