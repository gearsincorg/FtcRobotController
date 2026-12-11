#!/usr/bin/env python3
"""Recompute the straight RPM line from shot_table_half_boost.csv (rows 24 in and up).
Usage: python fit_line.py   (needs numpy)"""
import csv, numpy as np
from pathlib import Path
rows = list(csv.DictReader(open(Path(__file__).with_name("shot_table_half_boost.csv"))))
d = np.array([float(r["dist_in"]) for r in rows]); rpm = np.array([float(r["rpm"]) for r in rows])
k = d >= 24
m, b = np.polyfit(d[k], rpm[k], 1)
res = rpm[k] - (m * d[k] + b)
print(f"RPM = {m:.3f} * in + {b:.1f}   (rms {np.sqrt((res**2).mean()):.1f}, max {abs(res).max():.1f})")
for x in d:
    print(f"{x:5.1f} in  {round(m * max(x, 24.0) + b):5d} rpm")
