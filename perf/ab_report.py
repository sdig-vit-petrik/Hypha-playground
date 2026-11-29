#!/usr/bin/env python3
"""The report of perf/ab.sh: each node's instructions retired per second (millions) and CPU, mean and spread over the
runs of side A (<out>/A-<i>) and side B (<out>/B-<i>), and the change from A to B.

usage: perf/ab_report.py <out>
"""
import glob
import statistics
import sys


def rates(run):
    def read(path):
        rows, at = {}, None
        for line in open(path):
            fields = line.split()
            if fields[0] == "#":
                at = float(fields[2])
            elif len(fields) >= 7 and fields[3] != "gone":
                rows[fields[0]] = [int(x) for x in fields[3:7]]
        return rows, at
    warm, warm_at = read(f"{run}/warm.txt")
    end, end_at = read(f"{run}/end.txt")
    seconds = end_at - warm_at
    return {name: ((end[name][0] - counts[0]) / seconds / 1e6,
                   100 * (end[name][2] + end[name][3] - counts[2] - counts[3]) / 1e9 / seconds)
            for name, counts in warm.items() if name in end}


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    sides = {side: [rates(run) for run in sorted(glob.glob(f"{sys.argv[1]}/{side}-*/")) ] for side in "AB"}
    if not sides["A"] or not sides["B"]:
        sys.exit("perf/ab_report.py: no runs of both sides")
    print(f"{'node':32s} {'A Minstr/s':>16s} {'B Minstr/s':>16s} {'change':>8s} {'A CPU':>8s} {'B CPU':>8s}")
    total = {"A": 0.0, "B": 0.0}
    for node in sides["A"][0]:
        values = {side: [run[node] for run in sides[side] if node in run] for side in "AB"}
        if not values["A"] or not values["B"]:
            continue
        mean = {side: statistics.mean(v[0] for v in values[side]) for side in "AB"}
        spread = {side: statistics.pstdev(v[0] for v in values[side]) for side in "AB"}
        cpu = {side: statistics.mean(v[1] for v in values[side]) for side in "AB"}
        for side in "AB":
            total[side] += mean[side]
        change = 100 * (mean["B"] - mean["A"]) / mean["A"] if mean["A"] else float("nan")
        print(f"{node:32s} {mean['A']:9.2f} ±{spread['A']:5.2f} {mean['B']:9.2f} ±{spread['B']:5.2f} {change:7.1f}%"
              f" {cpu['A']:7.2f}% {cpu['B']:7.2f}%")
    print(f"{'TOTAL':32s} {total['A']:16.2f} {total['B']:16.2f} {100 * (total['B'] - total['A']) / total['A']:7.1f}%")
    print(f"({len(sides['A'])} + {len(sides['B'])} runs)")


if __name__ == "__main__":
    main()
