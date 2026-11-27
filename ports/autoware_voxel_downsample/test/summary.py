#!/usr/bin/env python3
"""Summary of one run of test/performance.sh: python3 summary.py <performance dir>.

- source.txt: the sends, the refused publishes, the outputs received, and the input-to-output time
  measured by the source's subscriber (its stamp to its arrival).
- state.csv: the node's own cycle counters on ~/state, published once a second. The step times
  there are the last and the largest step; a percentile of the once-a-second samples is not a
  percentile of the steps, so it is reported only as a sample.
- ps.txt: the node's cumulative CPU time and resident memory, once a second. The CPU per step is
  the cumulative CPU time divided by the steps the node counted.
"""

import csv
import statistics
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
        last = states[-1]
        print("cycle counters at the last ~/state sample (of {} samples):".format(len(states)))
        print(
            "  {}: steps={} missed_periods={} overruns={} output_drops={} input_drops={} "
            "largest_step_ms={:.2f}".format(
                last["cycles0.name"],
                last["cycles0.steps"],
                last["cycles0.missed_periods"],
                last["cycles0.overruns"],
                last["cycles0.output_drops"],
                last["inputs0.dropped"],
                int(last["cycles0.max_step_nanos"]) / 1e6,
            )
        )
        once_a_second = [
            int(row["cycles0.last_step_nanos"]) / 1e6
            for row in states
            if int(row["cycles0.last_step_nanos"]) > 0
        ]
        if once_a_second:
            print(
                "  last step, once-a-second samples (ms): n={} median={:.2f} max={:.2f}".format(
                    len(once_a_second), statistics.median(once_a_second), max(once_a_second)
                )
            )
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
        if states and int(states[-1]["cycles0.steps"]) > 0:
            steps = int(states[-1]["cycles0.steps"])
            print("CPU per step: {:.1f} ms ({} steps)".format(1000.0 * total_cpu / steps, steps))

    for name in ("hz.txt", "bw.txt"):
        lines = [line.strip() for line in (out / name).read_text().splitlines() if line.strip()]
        print("{}: {}".format(name, lines[-1] if lines else "(empty)"))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: summary.py <performance dir>")
    main(sys.argv[1])
