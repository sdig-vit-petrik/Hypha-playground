#!/usr/bin/env python3
"""usage: analyze.py <rate_hz> <csv> [--hist]

Reads a csv of bare_cycle, sleep_loop or ros_timer and prints, in ms: the lateness (entry - scheduled:
median, p99, max), the interval between entries (mean, standard deviation, min, max), the CPU and the
missed periods. Where the csv has no scheduled time (bare_cycle) the grid is inferred: the step's
index plus the periods missed so far, times the period (as the cycle computes it, int(1e9/rate) ns),
from the earliest wake-up seen; the lateness is then a lower bound (the true start of the grid is
at or before that). --hist adds a histogram of the lateness in 0.1 ms bins and of its fraction of a ms.
"""
import statistics
import sys


def pct(sorted_values, p):
    return sorted_values[min(len(sorted_values) - 1, int(p * len(sorted_values)))]


def main():
    rate = float(sys.argv[1])
    path = sys.argv[2]
    period = int(1e9 / rate)
    cpu = span = 0.0
    entries, sched, missed = [], [], []
    for line in open(path):
        if line.startswith("# "):
            for field in line[2:].split():
                key, value = field.split("=")
                cpu, span = (float(value), span) if key == "cpu_s" else (cpu, float(value))
            continue
        if line.startswith("entry"):
            continue
        entry, scheduled, _wall, miss = line.rstrip("\n").split(",")
        entries.append(int(entry))
        sched.append(int(scheduled) if scheduled else None)
        missed.append(int(miss))
    inferred = sched[0] is None
    if inferred:
        index, grid = 0, []
        for n, miss in enumerate(missed):
            index += 1 + (miss if n else 0)
            grid.append(index)
        origin = min(e - k * period for e, k in zip(entries, grid))
        sched = [origin + k * period for k in grid]
    late = [(e - s) / 1e6 for e, s in zip(entries[1:], sched[1:])]
    interval = [(b - a) / 1e6 for a, b in zip(entries, entries[1:])]
    late_sorted = sorted(late)
    print(
        f"rows={len(entries)} {'(grid inferred)' if inferred else ''} "
        f"late_ms: median={statistics.median(late):.3f} p99={pct(late_sorted, .99):.3f} max={late_sorted[-1]:.3f} "
        f"| interval_ms: mean={statistics.mean(interval):.4f} sd={statistics.pstdev(interval):.4f} "
        f"min={min(interval):.3f} max={max(interval):.3f} | cpu={100 * cpu / span:.2f}% missed={sum(missed)}"
    )
    if "--hist" in sys.argv:
        bins = {}
        for value in late:
            bins[int(value * 10)] = bins.get(int(value * 10), 0) + 1
        print("late histogram (0.1 ms bins, count): " + " ".join(f"{k / 10:.1f}:{v}" for k, v in sorted(bins.items())))
        fraction = [0] * 10
        for value in late:
            fraction[int((value % 1.0) * 10)] += 1
        print("late mod 1 ms (0.1 ms bins): " + " ".join(str(v) for v in fraction))


main()
