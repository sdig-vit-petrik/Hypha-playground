#!/usr/bin/env python3
"""Summary of one run of test/performance.sh: python3 summary.py <performance dir>.

- source.txt: the sends, the refused publishes, the outputs received, and the input-to-output time
  measured by the source's subscriber (its stamp to its arrival).
- state.csv: the node's ~/state, published once a second: the verdict and drops of its input.
- ps.txt: the node's cumulative CPU time and resident memory, once a second.
"""

import csv
import sys
from pathlib import Path


def read_rows(path):
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def parse_cpu_time(text):
    """macOS `ps -o time=` gives [H:]MM:SS.ss; return seconds."""
    seconds = 0.0
    for part in text.split(":"):
        seconds = seconds * 60.0 + float(part)
    return seconds


def main(directory):
    out = Path(directory)
    print("source: " + (out / "source.txt").read_text().strip().replace("\n", " | "))

    states = read_rows(out / "state.csv")
    if states:
        print("input at the last ~/state sample (of {} samples): dropped={}".format(
            len(states), states[-1]["inputs0.dropped"]))
        print("  verdicts of input at the samples: " + ", ".join(
            sorted({row["inputs0.verdict"] for row in states})))

    samples = []
    for line in (out / "ps.txt").read_text().splitlines():
        fields = line.split()
        if len(fields) >= 3:
            samples.append((float(fields[0]), parse_cpu_time(fields[1]), float(fields[2])))
    if len(samples) >= 2:
        total_cpu = samples[-1][1] - samples[0][1]
        total_wall = samples[-1][0] - samples[0][0]
        rss = [kib for _, _, kib in samples]
        print(
            "node CPU share over the run: {:.1f} % of one core ({:.2f} s CPU in {:.1f} s)".format(
                100.0 * total_cpu / total_wall, total_cpu, total_wall
            )
        )
        print(
            "node resident memory: min {:.1f} MiB, max {:.1f} MiB".format(
                min(rss) / 1024, max(rss) / 1024
            )
        )

    for name in ("hz.txt", "bw.txt"):
        lines = [line.strip() for line in (out / name).read_text().splitlines() if line.strip()]
        print("{}: {}".format(name, lines[-1] if lines else "(empty)"))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: summary.py <performance dir>")
    main(sys.argv[1])
