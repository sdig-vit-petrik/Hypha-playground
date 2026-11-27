#!/usr/bin/env python3
"""usage: ekf_intervals.py <output.csv>...   The interval between consecutive outputs of a comparison run:
by stamp (stamp_ns) and by the probe's receive time (t_received_ns): mean, standard deviation, min, max (ms)."""
import csv
import statistics
import sys

for path in sys.argv[1:]:
    rows = list(csv.DictReader(open(path)))
    for column in ("stamp_ns", "t_received_ns"):
        v = [int(r[column]) for r in rows]
        d = [(b - a) / 1e6 for a, b in zip(v, v[1:])]
        print(f"{path} {column}: n={len(d)} mean={statistics.mean(d):.3f} sd={statistics.pstdev(d):.3f} min={min(d):.2f} max={max(d):.2f}")
