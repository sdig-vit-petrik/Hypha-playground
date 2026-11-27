#!/usr/bin/env python3
"""usage: report.py <work dir> <params.toml>   >  report.md

The report of the robot_localization comparison, from what scripts/compare-ros.sh left in the work
directory: meta.env and, per run (<side>-<phase>), the files of compare/report.py and sent.csv.
output.csv has one row per `/odometry/filtered` message of the run (ros_probe.py). A notes.md
beside <params.toml> is appended.

The filter runs on a timer and stamps its output with the time of the update, so two runs of the
same node differ. The real-time runs (paced, paced-repeat, full) are therefore compared by the
state interpolated at the same times, and a node against itself gives the noise band. In a
lockstep run the probe sets the clock, every update sees the same messages, and the outputs of
the update k are compared one by one.
"""
import bisect
import csv
import math
import statistics
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from generate_input import truth  # noqa: E402
from report import (SIDE_NAMES, SIDES, Run, ms, node_logs, percentile, preamble,  # noqa: E402
                    rate_hz, read_meta, table)

REAL_TIME = ("paced", "paced-repeat", "full")
LOCKSTEP = ("lockstep", "lockstep-repeat")
GRID_S = 0.01
STATE = (("x", "m"), ("y", "m"), ("yaw", "rad"), ("vx", "m/s"), ("vy", "m/s"), ("wz", "rad/s"))
UNUSED_IN_2D = ("z", "roll", "pitch", "vz", "wx", "wy")
VARIANCE = ("var_x", "var_y", "var_yaw", "var_vx", "var_vy", "var_wz")


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def euler(row):
    qx, qy, qz, qw = (float(row[c]) for c in ("qx", "qy", "qz", "qw"))
    return {"roll": math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)),
            "pitch": math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx)))),
            "yaw": math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))}


class Track:
    """The outputs of a run up to the time until_s of the trajectory, as functions of that time: the
    state variables of STATE and UNUSED_IN_2D, and the variances of VARIANCE. (The input ends at
    until_s; the outputs after it are the filter running on without measurements.)"""

    def __init__(self, run, until_s):
        rows = sorted((r for r in run.rows.values() if int(r["t_ns"]) / 1e9 <= until_s), key=lambda r: int(r["t_ns"]))
        self.t = [int(r["t_ns"]) / 1e9 for r in rows]
        names = [n for n, _ in STATE] + list(UNUSED_IN_2D) + list(VARIANCE)
        self.values = {n: [] for n in names}
        for row in rows:
            row = {**row, **euler(row)}
            for name in names:
                self.values[name].append(float(row[name]))

    def at(self, name, t):
        """The variable at time t by linear interpolation; an angle goes the short way round."""
        i = max(1, bisect.bisect_left(self.t, t))
        a, b = self.values[name][i - 1], self.values[name][i]
        step = wrap(b - a) if name in ("roll", "pitch", "yaw") else b - a
        return a + (t - self.t[i - 1]) / (self.t[i] - self.t[i - 1]) * step


def difference(name, a, b):
    return wrap(a - b) if name in ("roll", "pitch", "yaw") else a - b


class Stats:
    """The largest absolute value, the RMS and the mean of a list of differences."""

    def __init__(self, differences):
        self.max = max(abs(d) for d in differences)
        self.rms = math.sqrt(statistics.fmean(d * d for d in differences))
        self.mean = statistics.fmean(differences)

    def __str__(self):
        return f"{self.max:.2e} / {self.rms:.2e}"


def real_time_stats(a, b):
    """Per state variable, the differences of two real-time runs at the same times: the grid of
    GRID_S over the time both have."""
    first, last = max(a.t[0], b.t[0]), min(a.t[-1], b.t[-1])
    grid = [first + i * GRID_S for i in range(int((last - first) / GRID_S) + 1)]
    return {n: Stats([difference(n, a.at(n, t), b.at(n, t)) for t in grid]) for n, _ in STATE}


def pooled(stats):
    """Several Stats of one variable as one: the largest maximum and the RMS over all."""
    return (max(s.max for s in stats), math.sqrt(statistics.fmean(s.rms ** 2 for s in stats)))


def real_time_section(tracks, meta):
    self_stats = {side: real_time_stats(tracks[side, "paced"], tracks[side, "paced-repeat"]) for side in SIDES}
    cross = {(i, j): real_time_stats(tracks["ros", i], tracks["hypha", j])
             for i in ("paced", "paced-repeat") for j in ("paced", "paced-repeat")}
    full = real_time_stats(tracks["ros", "full"], tracks["hypha", "full"])
    rows = []
    for name, unit in STATE:
        worst, rms = pooled([c[name] for c in cross.values()])
        band = max(self_stats[s][name].rms for s in SIDES)
        rows.append((f"{name} [{unit}]", self_stats["ros"][name], self_stats["hypha"][name],
                     f"{worst:.2e} / {rms:.2e}", f"{rms / band:.2f}",
                     f"{statistics.fmean(c[name].mean for c in cross.values()):+.2e}", full[name]))
    unused = max(abs(v) for t in tracks.values() for n in UNUSED_IN_2D for v in t.values[n])
    return "\n".join([
        "Each cell is the largest absolute difference / the RMS difference of the two runs over the "
        f"time both cover, the state of each interpolated linearly onto a grid of {GRID_S * 1000:g} ms "
        f"({meta['duration_s']} s of trajectory, {len(tracks['ros', 'paced'].t)} outputs of the ROS 1 "
        f"and {len(tracks['hypha', 'paced'].t)} of the Hypha paced run). The noise band is how much a node "
        "differs from itself: the first paced run against the repeat. ROS 1 against Hypha is all four "
        "pairs of a ROS 1 and a Hypha run of the paced input: the largest maximum and the RMS of all "
        "four. The ratio is that RMS over the larger of the two bands' RMS; the mean is the signed "
        "mean of ROS 1 minus Hypha over the four. The full run (a different input, four times the "
        "rate) has no repeat: it is compared as run.", "",
        table(["variable", "ROS 1 against ROS 1 (band)", "Hypha against Hypha (band)",
               "ROS 1 against Hypha, four pairs", "ratio to the band", "mean", "full run, ROS 1 against Hypha"],
              rows), "",
        f"`z`, `roll`, `pitch`, `vz`, `wx` and `wy` (zero in 2D mode): the largest absolute value in any run of "
        f"either side is {unused:.1e}."])


def row_value(row, name):
    return {**row, **euler(row)}[name] if name in ("roll", "pitch", "yaw") else float(row[name])


def lockstep_stats(a, b):
    """Per variable (state, then variance), the Stats of the differences over the updates both have;
    the variances as relative differences. Also the numbers of updates and of rows equal bit for bit."""
    ks = sorted(a.keys() & b.keys())
    out = {}
    for name in [n for n, _ in STATE] + list(VARIANCE):
        diffs = []
        for k in ks:
            x, y = row_value(a[k], name), row_value(b[k], name)
            diffs.append(difference(name, x, y) if name not in VARIANCE else (x - y) / y)
        out[name] = Stats(diffs)
    identical = sum(all(row_value(a[k], n) == row_value(b[k], n) for n, _ in STATE) for k in ks)
    return out, len(ks), identical


def lockstep_section(runs, period_ns, until_s):
    by_k = {(side, phase): {round(int(r["t_ns"]) / period_ns): r for r in runs[phase][side].rows.values()
                            if int(r["t_ns"]) / 1e9 <= until_s}
            for side in SIDES for phase in LOCKSTEP}
    pairs = {"ROS 1 against its repeat": (("ros", "lockstep"), ("ros", "lockstep-repeat")),
             "Hypha against its repeat": (("hypha", "lockstep"), ("hypha", "lockstep-repeat")),
             "ROS 1 against Hypha": (("ros", "lockstep"), ("hypha", "lockstep")),
             "ROS 1 against Hypha, the repeats": (("ros", "lockstep-repeat"), ("hypha", "lockstep-repeat"))}
    results = {label: lockstep_stats(by_k[a], by_k[b]) for label, (a, b) in pairs.items()}
    out = [table(["pair", "updates in both", "updates with every state variable equal bit for bit"],
                 [(label, n, f"{identical} ({100 * identical / n:.1f} %)")
                  for label, (_, n, identical) in results.items()]), "",
           "Largest absolute difference / RMS difference over the updates both runs have; the "
           "variances (diagonal of the covariances) as relative differences.", ""]
    names = [(f"{n} [{u}]", n) for n, u in STATE] + [(n, n) for n in VARIANCE]
    out.append(table(["variable", *results], [(label, *(r[0][n] for r in results.values())) for label, n in names]))
    return "\n".join(out)


def truth_errors(track, skip_s):
    """Per variable of STATE's four that the trajectory knows, the Stats of the error of the output
    (state minus truth) over the outputs from skip_s on."""
    cases = {"position [m]": [], "yaw [rad]": [], "speed vx [m/s]": [], "yaw rate wz [rad/s]": []}
    for i, t in enumerate(track.t):
        if t < skip_s:
            continue
        s = truth(t)
        cases["position [m]"].append(math.hypot(track.values["x"][i] - s["x"], track.values["y"][i] - s["y"]))
        cases["yaw [rad]"].append(wrap(track.values["yaw"][i] - s["yaw"]))
        cases["speed vx [m/s]"].append(track.values["vx"][i] - s["speed"])
        cases["yaw rate wz [rad/s]"].append(track.values["wz"][i] - s["yaw_rate"])
    return {k: Stats(v) for k, v in cases.items()}


def truth_section(tracks, skip_s):
    keys = [(s, p) for p in REAL_TIME + LOCKSTEP for s in SIDES]
    errors = {key: truth_errors(tracks[key], skip_s) for key in keys}
    names = list(errors[keys[0]])
    return "\n".join([
        f"Each cell is the largest absolute error / the RMS error of the output (the state at the output's "
        f"stamp against the trajectory at that time) over the outputs from {skip_s:g} s on; the first "
        f"{skip_s:g} s are the filter finding the speed and the heading it did not start with.", "",
        table(["error", *(f"{SIDE_NAMES[s]} {p}" for s, p in keys)],
              [(n, *(errors[k][n] for k in keys)) for n in names])])


def inclusion_latencies(run, sent_path):
    """For each message of sent.csv, the time from its send to the arrival of the first output that
    is stamped at or after it (and arrived after the send), in ns."""
    outputs = sorted((int(r["t_ns"]), int(r["t_received_ns"])) for r in run.rows.values())
    stamps = [t for t, _ in outputs]
    latencies = []
    with open(sent_path, newline="") as f:
        for row in csv.DictReader(f):
            sent = int(row["t_sent_ns"])
            for stamp, received in outputs[bisect.bisect_left(stamps, int(row["t_ns"])):]:
                if received >= sent:
                    latencies.append(received - sent)
                    break
    return sorted(latencies)


def performance_section(work, runs, meta):
    keys = [(s, p) for p in REAL_TIME for s in SIDES]
    stats = {}
    for side, phase in keys:
        run = runs[phase][side]
        sent_path = work / f"{side}-{phase}" / "sent.csv"
        latencies = inclusion_latencies(run, sent_path)
        sent = sum(1 for _ in open(sent_path)) - 1
        stats[side, phase] = {
            "messages sent (IMU and odometry)": sent,
            "outputs": len(run.rows),
            "output rate (frequency 30 Hz)": f"{rate_hz(run.times('t_received_ns')):.2f} Hz",
            "output stamped at or after the message: min": ms(latencies[0]),
            "median": ms(statistics.median(latencies)),
            "p99": ms(percentile(latencies, 0.99)),
            "worst": ms(latencies[-1]),
            "CPU of the node, mean": f"{run.cpu['mean']:.1f} % of one CPU",
            "CPU of the node, max of 1 s samples": f"{max(run.cpu['shares']):.1f} % of one CPU",
            "resident memory, mean": f"{statistics.mean(run.cpu['rss_mb']):.1f} MB",
            "resident memory, max": f"{max(run.cpu['rss_mb']):.1f} MB",
            "host load (1 minute) at the start": meta[f"{side}-{phase}_host_load"],
        }
    return table(["", *(f"{SIDE_NAMES[s]} {p}" for s, p in keys)],
                 [(k, *(stats[key][k] for key in keys)) for k in stats[keys[0]]])


def hypha_counts(work):
    """What the Hypha node reported about itself at the end of each real-time run (node_state.txt:
    a line per input, `<topic> dropped=.. rejected=..`, and one `cycle steps=..`)."""
    rows = []
    for phase in REAL_TIME:
        lines = [line.split() for line in (work / f"hypha-{phase}" / "node_state.txt").read_text().splitlines()]
        counts = {line[0]: dict(field.split("=") for field in line[1:]) for line in lines}
        cycle = counts.pop("cycle")
        rows.append((phase, *(f"{c['dropped']} / {c['rejected']}" for c in counts.values()), cycle["steps"],
                     cycle["missed_periods"], cycle["overruns"], ms(int(cycle["max_step_ns"]))))
    return table(["Hypha run", *(f"`{topic}` dropped / rejected" for topic in counts), "steps", "missed periods",
                  "overruns", "longest step"], rows)


def main(work, params_path):
    work = Path(work)
    meta = read_meta(work / "meta.env")
    with open(params_path, "rb") as f:
        params = tomllib.load(f)["param"]
    frequency = next(p["ros_value"] for p in params if p["ros"] == "frequency")
    period_ns = int(1e9 / frequency)
    phases = REAL_TIME + LOCKSTEP
    runs = {phase: {side: Run(work, side, phase) for side in SIDES} for phase in phases}
    until_s = float(meta["duration_s"])
    tracks = {(side, phase): Track(runs[phase][side], until_s) for side in SIDES for phase in phases}
    preamble(meta, runs, params,
             f"Input: {meta['duration_s']} s of a vehicle driving a figure of eight (seed {meta['seed']}), "
             f"an IMU at {meta['paced_rate_hz']} Hz and odometry at half that rate (the paced and lockstep runs), "
             f"at {meta['rate_hz']} Hz and half that (the full run); the same input file for both sides.")
    print("## Functional comparison, real time")
    print()
    print(real_time_section(tracks, meta))
    print()
    print("## Functional comparison, lockstep")
    print()
    print(lockstep_section(runs, period_ns, until_s))
    print()
    print("## Against the trajectory")
    print()
    print(truth_section(tracks, 2.0))
    print()
    print("## Performance")
    print()
    print(performance_section(work, runs, meta))
    print()
    print("What the Hypha node counts about itself (its last `~/state` of each run; ROS 1 counts nothing the probe can read):")
    print()
    print(hypha_counts(work))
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

- **Real-time runs.** The probe stamps each message with the wall time at the start of the replay
  plus the row's time and sends it at that time. The filter's timer is the node's own, so which
  messages fall into which update depends on the arrival times, and two runs of one node differ.
  Four runs of the paced input (a ROS 1 pair and a Hypha pair) give the noise band of each side
  from one pair; one pair is a sample of one, not a distribution. The `full` run has a different
  input (four times the rate), so it has no counterpart to measure its noise.
- **Comparison at matched times.** Outputs are stamped with the time of the update, so the outputs
  of two runs are at different times. Each run's state is interpolated linearly onto the same grid
  of the trajectory time (stamp less the start of the replay; the angle the short way round). The
  linear interpolation of the trajectory itself between two points 33 ms apart is off by at most
  7.5e-5 (x), 1.5e-4 (y), 8.5e-5 (yaw), 1.3e-4 (vx) and 2.4e-4 (wz): a floor under every number of
  this comparison that is of that size or less.
- **Lockstep.** Both nodes run on simulated time and the probe sets the clock, so an update sees
  exactly the messages stamped before its time. ROS 1: `/use_sim_time` is set on the master before
  the node starts; the probe publishes `/clock` at the start time, then for each update time of
  the filter (the start plus k periods of 33 333 333 ns) sends the messages stamped before it,
  waits 5 ms for them to cross the sockets, publishes `/clock` at the update time and waits for
  the output of that update before the next step. Hypha: the node has `HYPHA_USE_SIM_TIME=1` and
  the probe is the clock driver (`Cycle::setClockDriver`, replay-flow-control.md 4.5) with a
  step of 5 ms, the participant `ekf_localization_node`: a step sends the rows due and then
  `/clock`; the filter's cycle runs the deadlines of its own grid (multiples of its period) as
  the clock passes them, each seeing the messages sent before it, and the driver's next step
  waits for its acknowledgement. The first clock value is a multiple of the period of the
  filter and of the driver's step, so the grids of the two sides coincide. Outputs are matched
  by the index of the update (their stamp over the period; the stamps of the two sides differ by
  less than 1 us, the rounding of a time in seconds as a double). The Hypha probe sends nothing in
  its first step, which is at the start value and runs before the filter has joined: what it sent
  there was lost when the filter had not subscribed yet (the first IMU sample, in 5 of 14 runs
  before this was changed); the rows due at it go out in the second step, with the same stamps.
- **Latency.** A measurement is "included" in the first output that is stamped at or after the
  measurement's stamp and arrived after the measurement was sent. The filter integrates a message
  in the first update at or after its arrival, so this is a lower bound: an update that falls
  between the stamp and the arrival of a message is counted as including it and does not. It is
  dominated by the period of the filter. The probes' send and receive work and the transports (ROS
  1: TCPROS over loopback, `rospy`; Hypha: iceoryx2, C++) are in it.
- **Measurements dropped.** ROS 1 gives no count that the probe can read (the node is not
  instrumented). The Hypha node's `~/state` has them per input (`dropped`: a sample lost before the
  step took it; `rejected`: refused by the age limit `silence_ms`), in the table above. A lockstep
  run in which the two sides agree to rounding says that neither lost a message there.
- **Errors against the trajectory.** The trajectory is analytic (`generate_input.truth`); the
  sensors add the noise of the input's `sigma_*` columns. Errors are of the output's state at its
  stamp, from 2 s on, and up to the end of the input.
- **CPU and memory** are those of `compare/report.py`: `/proc/<pid>/stat` and `status` of the node
  process once a second for `duration_s` after the probe starts sending. Lockstep runs are not
  measured. Each real-time run happens once: there is no spread to quote besides the pair.
- The ROS 1 probe is Python (`rospy`), the Hypha probe is C++; both ran on the CPUs 4 and 5 of the
  Docker VM, the node on 2 and 3. The ROS 1 side's `roscore` is on the probe's CPUs.
"""

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
