#!/usr/bin/env python3
"""Print the BOM grouped by category with a grand total (docs/bom.csv)."""
import csv, pathlib, collections
rows = list(csv.DictReader(open(pathlib.Path(__file__).resolve().parents[1] / "docs" / "bom.csv")))
by = collections.OrderedDict()
for r in rows:
    by.setdefault(r["category"], 0.0)
    by[r["category"]] += int(r["qty"]) * float(r["unit_usd"])
for c, v in by.items():
    print(f"{c:15s} ${v:7.2f}")
total = sum(by.values())
print(f"{'TOTAL':15s} ${total:7.2f}   (budget $700, margin ${700-total:.2f})")
