#!/usr/bin/env python3
"""Run the simulator N times with different noise seeds and print success statistics.
Usage: PYTHONPATH=src python3 tools/sim_batch.py 10"""
import contextlib
import io
import logging
import re
import sys

from wro_fe.main import main

n = int(sys.argv[1]) if len(sys.argv) > 1 else 5
res = []
for seed in range(1, n + 1):
    buf = io.StringIO()
    logging.getLogger().handlers.clear()
    with contextlib.redirect_stdout(buf):
        main(["--sim", "--no-wait", "--seed", str(seed)])
    m = re.search(r"RUN SUMMARY (\{.*\})", buf.getvalue())
    s = eval(m.group(1)) if m else {}
    res.append(s)
    print(f"seed {seed}: {s}")
served = sum(r.get("served", 0) for r in res)
att = sum(r.get("attempted", 0) for r in res)
print(f"\nserved {served}/{att} tasks over {n} runs; mean collisions "
      f"{sum(r.get('collisions', 0) for r in res) / n:.1f}; mean time {sum(r.get('time_s', 0) for r in res) / n:.0f} s")
