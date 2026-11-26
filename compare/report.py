#!/usr/bin/env python3
"""usage: report.py <work dir> <params.toml>   >  report.md

Writes the Markdown report of one comparison from what scripts/compare-ros.sh left in the
work directory: meta.env, and per run (<side>-<phase>, side ros or hypha, phase paced or full)
output.csv (one row per input row, see ros_probe.py), cpu.txt (sample_process.sh), node.log and
loadavg.txt. A notes.md beside <params.toml> is appended to the report.
"""
import csv
import math
import re
import statistics
import sys
import tomllib
from pathlib import Path

SIDES = ("ros", "hypha")
PHASES = ("paced", "full")
SIDE_NAMES = {"ros": "ROS 1", "hypha": "Hypha"}
TIMES = ("t_sent_ns", "t_received_ns", "tf_t_received_ns")
TEXT_FIELDS = ("frame_id", "tf_frames")
LOAD_LIMIT = 4.0
BURST_NS = 1_000_000
MAX_LOGGED = 8
ANSI_COLOUR = re.compile(r"\x1b\[[0-9;]*m")


def read_meta(path):
    meta = {}
    for line in path.read_text().splitlines():
        key, _, value = line.partition("=")
        meta.setdefault(key, []).append(value)
    return {k: v[0] if len(v) == 1 else v for k, v in meta.items()}


def read_rows(path):
    with open(path, newline="") as f:
        return {int(row["stamp_ns"]): row for row in csv.DictReader(f)}


def ms(ns):
    return f"{ns / 1e6:.3f} ms"


def percentile(sorted_values, fraction):
    return sorted_values[max(math.ceil(fraction * len(sorted_values)) - 1, 0)]


def rate_hz(times_ns):
    return (len(times_ns) - 1) / ((max(times_ns) - min(times_ns)) / 1e9)


def toml_literal(value):
    if value is None:
        return "(absent)"
    return f"`{str(value).lower() if isinstance(value, bool) else value}`"


def table(header, rows):
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(str(c) for c in row) + " |" for row in rows]
    return "\n".join(lines)


class Run:
    """What one container left in <work>/<side>-<phase>."""

    def __init__(self, work, side, phase):
        directory = work / f"{side}-{phase}"
        self.rows = read_rows(directory / "output.csv")
        self.node_log = (directory / "node.log").read_text().splitlines()
        self.vm_load = (directory / "loadavg.txt").read_text().split()[:3]
        self.cpu = self.read_cpu(directory / "cpu.txt")

    @staticmethod
    def read_cpu(path):
        lines = path.read_text().splitlines()
        ticks_per_second = int(lines[0].split()[-1])
        samples = [tuple(float(v) for v in line.split()) for line in lines[1:]]
        shares = [100 * (b[1] - a[1]) / ticks_per_second / (b[0] - a[0])
                  for a, b in zip(samples, samples[1:])]
        return {"shares": shares,
                "mean": 100 * (samples[-1][1] - samples[0][1]) / ticks_per_second
                / (samples[-1][0] - samples[0][0]),
                "rss_mb": [s[2] / 1024 for s in samples]}

    def times(self, column):
        return [int(r[column]) for r in self.rows.values() if r[column] != ""]

    def stamps_with(self, column):
        return {s for s, r in self.rows.items() if r[column] != ""}

    def latencies(self):
        return sorted(int(r["t_received_ns"]) - int(r["t_sent_ns"])
                      for r in self.rows.values() if r["t_received_ns"] != "")

    def lost(self):
        return {s for s, r in self.rows.items() if r["t_sent_ns"] != "" and r["t_received_ns"] == ""}

    def bursts(self):
        """The stamps sent less than BURST_NS after the sample before (the probe was late)."""
        sent = [(s, int(r["t_sent_ns"])) for s, r in self.rows.items() if r["t_sent_ns"] != ""]
        return {s for (_, before), (s, t) in zip(sent, sent[1:]) if t - before < BURST_NS}


def numeric_columns(rows):
    first = next(iter(rows.values()))
    return [c for c in first if c != "stamp_ns" and c not in TIMES and c not in TEXT_FIELDS]


def quaternion_diffs(a, b, columns):
    """Per component, the largest |a - sign * b| with the sign that makes the two closest."""
    worst = {c: (0.0, None) for c in columns}
    flips = 0
    for stamp in a.keys() & b.keys():
        qa = [float(a[stamp][c]) for c in columns]
        qb = [float(b[stamp][c]) for c in columns]
        sign = 1.0 if sum(x * y for x, y in zip(qa, qb)) >= 0.0 else -1.0
        flips += sign < 0.0
        for c, x, y in zip(columns, qa, qb):
            if abs(x - sign * y) >= worst[c][0]:
                worst[c] = (abs(x - sign * y), stamp)
    return worst, flips


def field_diffs(a, b, columns):
    worst = {c: (0.0, None) for c in columns}
    equal = {c: 0 for c in columns}
    for stamp in a.keys() & b.keys():
        for c in columns:
            diff = abs(float(a[stamp][c]) - float(b[stamp][c]))
            equal[c] += diff == 0.0
            if diff >= worst[c][0]:
                worst[c] = (diff, stamp)
    return worst, equal


def functional(ros, hypha, quaternions):
    stamps = [(label, len(a), len(b), len(a & b), len(a - b), len(b - a))
              for label, column in (("/imu/data", "t_received_ns"), ("/tf", "tf_t_received_ns"))
              for a, b in [(ros.stamps_with(column), hypha.stamps_with(column))]]
    out = [table(["output", "ROS 1", "Hypha", "both", "ROS 1 only", "Hypha only"], stamps), ""]
    row_of = {stamp: i for i, stamp in enumerate(ros.rows)}
    for label, a, b in (("ROS 1 only", ros, hypha), ("Hypha only", hypha, ros)):
        only = sorted(row_of[s] for s in a.stamps_with("t_received_ns") - b.stamps_with("t_received_ns"))
        out += [f"`/imu/data` on {label}: {len(only)} rows" + (f", input rows {only[:10]}" if only else "")
                + (" and more" if len(only) > 10 else "") + ".", ""]

    both_imu = ros.stamps_with("t_received_ns") & hypha.stamps_with("t_received_ns")
    both_tf = ros.stamps_with("tf_t_received_ns") & hypha.stamps_with("tf_t_received_ns")
    if not both_imu or not both_tf:
        return "\n".join(out + ["No stamp has an output on both sides: nothing to compare."])
    pick = {"imu": ({s: ros.rows[s] for s in both_imu}, {s: hypha.rows[s] for s in both_imu}),
            "tf": ({s: ros.rows[s] for s in both_tf}, {s: hypha.rows[s] for s in both_tf})}
    in_quaternion = {c for q in quaternions for c in q}
    plain = [c for c in numeric_columns(ros.rows) if c not in in_quaternion and not c.startswith("tf_")]

    result = []
    for group in quaternions:
        a, b = pick["tf" if group[0].startswith("tf_") else "imu"]
        worst, flips = quaternion_diffs(a, b, group)
        result += [(c, d, s, f"up to sign; sign flipped at {flips} stamps") for c, (d, s) in worst.items()]
    worst, equal = field_diffs(*pick["imu"], plain)
    result += [(c, worst[c][0], worst[c][1], f"exactly equal at {equal[c]} of {len(both_imu)} stamps")
               for c in plain]
    mismatches = {"frame_id": sum(pick["imu"][0][s]["frame_id"] != pick["imu"][1][s]["frame_id"] for s in both_imu),
                  "tf_frames": sum(pick["tf"][0][s]["tf_frames"] != pick["tf"][1][s]["tf_frames"] for s in both_tf)}
    top = max(result, key=lambda r: r[1])
    out += [table(["field", "largest absolute difference", "at stamp_ns", "note"],
                  [(c, f"{d:.3e}", s, note) for c, d, s, note in result]), "",
            "Text fields that differ: " + ", ".join(f"`{c}` at {n} stamps" for c, n in mismatches.items()) + ".", "",
            f"Largest difference of all fields: {top[1]:.3e} (`{top[0]}`, stamp_ns {top[2]}). "
            f"Compared: {len(both_imu)} stamps of `/imu/data`, {len(both_tf)} of `/tf`."]
    return "\n".join(out)


def performance(runs):
    stats = {}
    for side, run in runs.items():
        latencies = run.latencies()
        sent, out = run.times("t_sent_ns"), run.times("t_received_ns")
        lost = run.lost()
        stats[side] = {
            "input rate": f"{rate_hz(sent):.2f} Hz",
            "output rate": f"{rate_hz(out):.2f} Hz",
            "outputs / inputs": f"{len(out)} / {len(sent)}",
            "latency min": ms(latencies[0]),
            "latency median": ms(statistics.median(latencies)),
            "latency p99": ms(percentile(latencies, 0.99)),
            "latency worst": ms(latencies[-1]),
            "CPU of the node, mean": f"{run.cpu['mean']:.1f} % of one CPU",
            "CPU of the node, max of 1 s samples": f"{max(run.cpu['shares']):.1f} % of one CPU",
            "resident memory, mean": f"{statistics.mean(run.cpu['rss_mb']):.1f} MB",
            "resident memory, max": f"{max(run.cpu['rss_mb']):.1f} MB",
            "samples lost (sent, no `/imu/data`)": f"{len(lost)} ({100 * len(lost) / len(sent):.2f} %)",
            "samples sent in a burst (< 1 ms after the one before)": len(run.bursts()),
            "lost samples that were sent in a burst": len(lost & run.bursts()),
        }
    return table(["", *(SIDE_NAMES[s] for s in runs)],
                 [(k, *(stats[s][k] for s in runs)) for k in stats[SIDES[0]]])


def node_logs(runs):
    """Per side, the lines of the node's output that warn or fail, without colour codes."""
    out = []
    for side, run in runs.items():
        lines = [ANSI_COLOUR.sub("", line).strip() for line in run.node_log]
        flagged = [line for line in lines if any(w in line.lower() for w in ("warn", "error", "fatal"))]
        out.append(f"- {SIDE_NAMES[side]}: {len(lines)} lines, {len(flagged)} with warn, error or fatal"
                   + (":" if flagged else "."))
        out += [f"  - `{line}`" for line in flagged[:MAX_LOGGED]]
        if len(flagged) > MAX_LOGGED:
            out.append(f"  - and {len(flagged) - MAX_LOGGED} more")
    return "\n".join(out)


def preamble(meta, runs, params, input_text):
    """Title, load averages, setup and parameter mapping of a report. `runs` is {phase: {side: Run}}."""
    loads = {(side, phase): float(meta[f"{side}-{phase}_host_load"]) for side in SIDES for phase in runs}
    print(f"# Compare with ROS 1: {meta['port']}")
    print()
    load_text = ", ".join(f"{SIDE_NAMES[s]} {p} {load:g}" for (s, p), load in loads.items())
    if max(loads.values()) >= LOAD_LIMIT:
        print(f"**Preliminary: host under load.** The 1 minute load average of the host at the start of each "
              f"run was: {load_text} (a final measurement needs every run below {LOAD_LIMIT:g}). "
              f"Read the timing and CPU numbers as an order of magnitude, not as a result.")
    else:
        print(f"Load average (1 minute) of the host at the start of each run: {load_text}; "
              f"every one below the limit of {LOAD_LIMIT:g}.")
    print()
    vm_loads = ", ".join(f"{SIDE_NAMES[s]} {p} {' '.join(runs[p][s].vm_load)}" for s in SIDES for p in runs)
    print(f"Run on {meta['date']}. Load average (1, 5, 15 minutes) of the Docker VM when each container "
          f"started: {vm_loads}.")
    print()
    print("## Setup")
    print()
    print(table(["", "ROS 1", "Hypha"], [
        ("node", f"released package `{meta['ros_version']}` (`ros:noetic`, Ubuntu 20.04)",
         f"the port, built from source against the SDK of commit `{meta['hypha_commit'][:12]}`"),
        ("image", f"`{meta['ros_image'][:19]}`", f"`{meta['builder_image']}` (Ubuntu 26.04)"),
        ("command", f"`{meta['ros_node']}`", f"`{meta['hypha_node']}`"),
    ]))
    print()
    print(f"Host: {meta['host']}. Docker: {meta['docker']}. The node runs on VM CPUs {meta['node_cpus']}, "
          f"the probe (and `roscore` on the ROS 1 side) on {meta['probe_cpus']}; each container may use both sets. "
          f"{input_text}")
    print()
    print("### Parameter mapping")
    print()
    print(table(["ROS 1 parameter", "value", "TOML key of the port", "value"],
                [(p["ros"], toml_literal(p["ros_value"]), f"`{p['toml']}`", toml_literal(p.get("toml_value")))
                 for p in params]))
    print()


def main(work, params_path):
    work = Path(work)
    meta = read_meta(work / "meta.env")
    runs = {phase: {side: Run(work, side, phase) for side in SIDES} for phase in PHASES}
    quaternions = [q.split(",") for q in meta["quaternion"]]
    with open(params_path, "rb") as f:
        params = tomllib.load(f)["param"]

    preamble(meta, runs, params,
             f"Input: {meta['duration_s']} s of the same synthetic IMU and magnetometer sequence (seed {meta['seed']}), "
             f"replayed at {meta['paced_rate_hz']} Hz (paced runs) and {meta['rate_hz']} Hz (full runs), "
             f"the same input file for both sides.")
    print("## Functional equivalence")
    print()
    print("Outputs are joined by `header.stamp`; a quaternion is compared up to sign.")
    for phase, title in (("paced", f"Paced run, {meta['paced_rate_hz']} Hz (the comparison of the outputs)"),
                         ("full", f"Full run, {meta['rate_hz']} Hz (as run: a node that lost a sample went on from a different state)")):
        print()
        print(f"### {title}")
        print()
        print(functional(runs[phase]["ros"], runs[phase]["hypha"], quaternions))
    print()
    print(f"## Performance ({meta['rate_hz']} Hz, full run)")
    print()
    print(performance(runs["full"]))
    print()
    print("Node log of the full run (what the node itself printed):")
    print()
    print(node_logs(runs["full"]))
    print()
    print(METHOD)
    notes = Path(params_path).with_name("notes.md")
    if notes.exists():
        print(notes.read_text())


METHOD = """## Method and limits

- Each node runs twice: a paced run at a low rate, where a node should lose no sample, for the
  comparison of the outputs, and a full run at the nominal rate for the performance numbers. A
  node that loses an input sample continues from another filter state than one that did not, so the
  outputs of a lossy run do not compare sample by sample; the full run is compared as run and
  its lost stamps are counted.
- All runs are in the same Docker VM on a laptop, one after the other, each alone in its
  container with the same cpuset. The probe runs in the same container as its node, on other
  VM CPUs. Other work on the host (load average above) and in the VM shares the machine's
  caches, memory bandwidth and thermal budget; pinning does not isolate that. Each run
  happens once: there is no spread to quote.
- The probe replays the input file at the rate of the run against a monotonic schedule. For each row
  it publishes the magnetometer message and then the IMU message with the same stamp. The stamps
  are the ones in the file, not the clock, so the filter sees the same `dt` on both sides.
- Latency is `t_received - t_sent` of `/imu/data` for the same `header.stamp`: `t_sent` is taken
  just before the IMU publish call, `t_received` on entering the callback of the output. It
  therefore includes the probe's publish and receive work, the transport both ways (ROS 1: TCPROS
  over loopback; Hypha: iceoryx2 shared memory) and the node's step. It is not the node's step
  time.
- The ROS 1 probe is Python (`rospy`), the Hypha probe is C++. The serialisation, the GIL and the
  deserialisation of the Python probe are inside the ROS 1 latency; the C++ probe of the Hypha
  side has a smaller cost of its own in the same places. The ROS 1 probe receives on callback threads, the Hypha probe on the thread that sends.
- The node's CPU share and resident memory come from `/proc/<pid>/stat` and `/proc/<pid>/status`
  once a second during the `duration_s` seconds after the probe starts sending, by
  `compare/sample_process.sh`. CPU time is counted in clock ticks of 10 ms, so a 1 s sample
  has a resolution of 1 %. `roscore` and the probe are not in the numbers.
- A probe that wakes late (host load) sends the samples it owes one after the other, a burst.
  Both probes do this. The table counts the bursts and, among the lost samples, those sent in one.
- "Samples lost" counts input rows with no `/imu/data` output with the same stamp. It does not
  say where the sample was lost (the probe's output queue, the transport, the node, the
  node's pairing rule).
- The nodes are not instrumented. The Hypha port is built Release (`CMAKE_BUILD_TYPE=Release`);
  the ROS 1 binary is the one the package archive ships.
"""

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
