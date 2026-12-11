#!/usr/bin/env python3
"""Expected-score calculator for the WRO 2027 FE Advanced missions.

Uses the official point values and the per-strategy success estimates in config/scoring.yaml.
Surprise Rule points (50 per mission) are unknown until the event and are reported separately.
Usage:  python3 tools/score_calc.py [config/scoring.yaml]
"""
import pathlib
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]


def _p_at_least_one(ps):
    q = 1.0
    for p in ps:
        q *= 1.0 - p
    return 1.0 - q


def mission1(pts: dict, s: dict) -> float:
    """E[score] for Route Replanning (without the Surprise Rule)."""
    # P(trip i delivers something on the right unit): in time * card right * picked
    picked = [t * s["card"] * s["pick"] for t in s["in_time_m1"][: pts["n_requested"]]]
    e = pts["leave_start"] * 0.99
    run = 0.0
    run += sum(p * pts["requested_removed"] for p in picked)
    place = s["full"] * pts["on_workbench_full"] + s["partial"] * pts["on_workbench_partial"] \
        + s["floor"] * pts["upright_on_mat"]
    run += sum(p * place for p in picked)
    any_removed = _p_at_least_one(picked)
    run += any_removed * pts["n_unrequested"] * pts["unrequested_stays"] * s["keep"]
    any_on_wb = _p_at_least_one([p * (s["full"] + s["partial"]) for p in picked])
    run += any_on_wb * (pts["one_in_workbench_zone"] + pts["one_outside_storage_zone"])
    run += any_removed * s["park"] * pts["parked"]
    return e + s["route"] * run


def mission2(pts: dict, s: dict) -> float:
    """E[score] for Product Classification (without the Surprise Rule)."""
    picked = [t * s["pick"] for t in s["in_time_m2"][: pts["n_boxes"]]]
    e = pts["leave_start"] * 0.99
    run = 0.0
    for p in picked:
        right = p * s["classify"]
        run += right * (s["full"] * pts["correct_full"] + s["partial"] * pts["correct_partial"])
        # wrong class or a failed placement still scores "upright anywhere" if the box stands
        run += (p - right * (s["full"] + s["partial"])) * 0.6 * pts["upright_on_mat"]
    any_right = _p_at_least_one([p * s["classify"] * (s["full"] + s["partial"]) for p in picked])
    run += any_right * pts["n_empty"] * pts["empty_box_stays"] * s["keep"]
    any_moved = _p_at_least_one(picked)
    run += any_moved * pts["one_outside_workbench_zone"]
    run += any_right * pts["one_in_storage_zone"]
    run += any_moved * s["park"] * pts["parked"]
    return e + s["route"] * run


def max_without_surprise(pts: dict, m: int) -> int:
    if m == 1:
        return (pts["leave_start"] + pts["n_requested"] * (pts["requested_removed"] + pts["on_workbench_full"])
                + pts["n_unrequested"] * pts["unrequested_stays"] + pts["one_in_workbench_zone"]
                + pts["one_outside_storage_zone"] + pts["parked"])
    return (pts["leave_start"] + pts["n_boxes"] * pts["correct_full"] + pts["n_empty"] * pts["empty_box_stays"]
            + pts["one_outside_workbench_zone"] + pts["one_in_storage_zone"] + pts["parked"])


def main() -> int:
    path = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "config" / "scoring.yaml"
    cfg = yaml.safe_load(path.read_text())
    m1max, m2max = max_without_surprise(cfg["mission1"], 1), max_without_surprise(cfg["mission2"], 2)
    print(f"max without Surprise Rule: M1 {m1max}, M2 {m2max} (each +{cfg['surprise_rule_points']} Surprise Rule)\n")
    print(f"{'strategy':28s} {'E[M1]':>7s} {'E[M2]':>7s} {'E[M1+M2]':>9s} {'share':>6s}")
    for name, s in cfg["strategies"].items():
        a, b = mission1(cfg["mission1"], s), mission2(cfg["mission2"], s)
        print(f"{name:28s} {a:7.1f} {b:7.1f} {a + b:9.1f} {100 * (a + b) / (m1max + m2max):5.0f}%")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
