#!/usr/bin/env python3
"""Run the simulator over N random official field setups and print score statistics.
Usage: PYTHONPATH=src python3 tools/sim_batch.py [mission 1|2] [N]"""
import contextlib
import io
import statistics
import sys

from wro_fe import main as main_mod

mission = int(sys.argv[1]) if len(sys.argv) > 1 else 1
n = int(sys.argv[2]) if len(sys.argv) > 2 else 10
res = []
for seed in range(1, n + 1):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        main_mod.main(["--sim", "--no-wait", "--mission", str(mission), "--seed", str(seed)])
    s = dict(main_mod.LAST_SUMMARY)
    res.append(s)
    sc = s.get("score", {})
    print(f"seed {seed:3d}: score {sc.get('total', 0):3d}  trips {s.get('trips_ok')}/{s.get('trips')}  "
          f"time {s.get('time_s'):5.1f}s  station {s['truth']['station']}  blocked {s['truth']['blocked']}  "
          f"collisions {s.get('collisions')}  run_over {s.get('run_over')}")
tot = [r.get("score", {}).get("total", 0) for r in res]
print(f"\nMission {mission}: mean score {statistics.mean(tot):.1f} / 100 (without Surprise Rule), "
      f"min {min(tot)}, max {max(tot)}; runs ended by a rule violation: "
      f"{sum(1 for r in res if r.get('run_over'))}; mean collisions "
      f"{statistics.mean(r.get('collisions', 0) for r in res):.2f}")
