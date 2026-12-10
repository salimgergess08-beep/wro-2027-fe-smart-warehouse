#!/usr/bin/env python3
"""Expected-score calculator.

Reads config/scoring.yaml and prints, for every strategy, the expected score
E = sum(points * attempts * p) and the share of the maximum score.
When the official point values are entered in the YAML, the numbers in
docs/03_strategy.md can be regenerated with:  python3 tools/score_calc.py
"""
import pathlib
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]


def expected_scores(cfg: dict) -> dict:
    tasks = {t["id"]: t for t in cfg["tasks"]}
    max_score = sum(t["points"] * t["count"] for t in tasks.values())
    out = {}
    for name, strat in cfg["strategies"].items():
        e = 0.0
        for tid, est in strat.items():
            t = tasks[tid]
            attempts = min(est["attempts"], t["count"])
            e += t["points"] * attempts * est["p"]
        out[name] = (e, max_score)
    return out


def main() -> int:
    path = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "config" / "scoring.yaml"
    cfg = yaml.safe_load(path.read_text())
    if not cfg.get("official"):
        print("WARNING: point values are placeholders (official: false)\n")
    print(f"{'strategy':28s} {'expected':>9s} {'max':>5s} {'share':>6s}")
    for name, (e, m) in expected_scores(cfg).items():
        print(f"{name:28s} {e:9.2f} {m:5d} {100*e/m:5.0f}%")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
