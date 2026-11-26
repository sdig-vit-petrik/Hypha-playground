#!/usr/bin/env python3
"""usage: report.py <work dir> <params.toml>   >  report.md

The report of the twist_mux comparison, from what scripts/compare-ros.sh left in the work
directory: meta.env, the input of each kind of run (input-paced.csv, input-full.csv) and, per
run (<side>-<phase>), the files of compare/report.py and probe.log. An output.csv has one row
per event of the input (ros_probe.py). A notes.md beside <params.toml> is appended.

A velocity message is forwarded when its row has t_received_ns. Two things can make two runs
of the same node disagree on a message, and the report looks for them in every message that
differs:

- Timing. `Reference` applies the rules of twist_mux to the times at which a run sent its
  events and finds the smallest shift of the message (up to MAX_SHIFT_MS) that changes the
  verdict: the margin of the message. A message with a small margin sits at a timeout or lock
  edge, or races another input.
- A second message of the same input within SAME_INPUT_MS. The ROS 1 node subscribes with a
  queue of one: of two messages that arrive before its callback runs, it sees the newer.
"""
import bisect
import csv
import statistics
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from report import (SIDE_NAMES, SIDES, Run, ms, node_logs, percentile, preamble,  # noqa: E402
                    rate_hz, read_meta, table)
from ros_args import ros_values  # noqa: E402

PHASES = ("paced", "paced-repeat", "full")
SHIFT_STEP_MS = 0.5
MAX_SHIFT_MS = 50.0
SAME_INPUT_MS = 5.0
BURST_NS = 1_000_000
MAX_LISTED = 40


class Script:
    """The events of an input file, in time order."""

    def __init__(self, path):
        with open(path, newline="") as f:
            self.events = [{**row, "stamp": int(row["stamp_ns"])} for row in csv.DictReader(f)]
        self.velocity = [e for e in self.events if e["kind"] == "velocity"]
        self.start = self.events[0]["stamp"]

    def second(self, stamp):
        return (stamp - self.start) / 1e9

    def burst_stamps(self):
        """The stamps of the velocity messages of two inputs less than BURST_NS apart."""
        return {e["stamp"] for a, b in zip(self.velocity, self.velocity[1:])
                if b["stamp"] - a["stamp"] < BURST_NS and a["input"] != b["input"] for e in (a, b)}


class Reference:
    """The rules of twist_mux, applied to the times at which one run sent each event."""

    def __init__(self, config, script, run):
        self.velocity, self.locks = config["topics"], config["locks"]
        self.times = {i["name"]: [] for i in self.velocity + self.locks}
        self.values = {name: [] for name in self.times}
        self.sent = {}
        for event in script.events:
            sent = int(run.rows[event["stamp"]]["t_sent_ns"])
            self.sent[event["stamp"]] = sent
            self.times[event["input"]].append(sent)
            self.values[event["input"]].append(int(event["value"]))

    def facts(self, name, t):
        """Per input, as the message of input `name` arrives at time t: a lock is locked or
        free, a velocity input usable or expired."""
        facts = {}
        for lock in self.locks:
            last = self.last(lock["name"], t)
            expired = lock["timeout"] > 0 and (last is None or t - last[0] > lock["timeout"] * 1e9)
            facts[lock["name"]] = "locked" if expired or (last is not None and last[1]) else "free"
        for velocity in self.velocity:
            last = self.last(velocity["name"], t)
            expired = velocity["name"] != name and velocity["timeout"] > 0 and (
                last is None or t - last[0] > velocity["timeout"] * 1e9)
            facts[velocity["name"]] = "expired" if expired else "usable"
        return facts

    def last(self, name, t):
        """The newest event of the input sent before t, as (time, value), or None."""
        i = bisect.bisect_left(self.times[name], t)
        return (self.times[name][i - 1], self.values[name][i - 1]) if i else None

    def forwarded(self, name, facts):
        lock_priority = max((lock["priority"] for lock in self.locks if facts[lock["name"]] == "locked"),
                            default=0)
        winner, best = None, 0
        for velocity in self.velocity:
            if facts[velocity["name"]] == "usable" and velocity["priority"] >= lock_priority \
                    and best < velocity["priority"]:
                winner, best = velocity["name"], velocity["priority"]
        return winner == name

    def verdict(self, event):
        t = self.sent[event["stamp"]]
        return self.forwarded(event["input"], self.facts(event["input"], t))

    def margin(self, event):
        """(ms, what changes) for the smallest shift of the message that changes the verdict, or None."""
        name, t = event["input"], self.sent[event["stamp"]]
        base = self.facts(name, t)
        for step in range(1, int(MAX_SHIFT_MS / SHIFT_STEP_MS) + 1):
            for sign in (1, -1):
                shift = sign * step * SHIFT_STEP_MS
                moved = self.facts(name, t + round(shift * 1e6))
                if self.forwarded(name, moved) != self.forwarded(name, base):
                    changes = ", ".join(f"{k} {base[k]} to {moved[k]}" for k in base if base[k] != moved[k])
                    return abs(shift), f"{changes} at {shift:+g} ms"
        return None

    def same_input_gap(self, event):
        """The time in ms to the nearest other message of the same input."""
        times, t = self.times[event["input"]], self.sent[event["stamp"]]
        i = bisect.bisect_left(times, t)
        return min(abs(times[j] - t) for j in (i - 1, i + 1) if 0 <= j < len(times)) / 1e6


class Analysis:
    """One run: its rows, its input and its reference."""

    def __init__(self, work, config, side, phase):
        self.run = Run(work, side, phase)
        self.probe_log = (work / f"{side}-{phase}" / "probe.log").read_text().strip()
        self.script = Script(work / f"input-{phase.removesuffix('-repeat')}.csv")
        self.reference = Reference(config, self.script, self.run)
        self.margins = {}

    def forwarded(self):
        return {e["stamp"] for e in self.script.velocity if self.run.rows[e["stamp"]]["t_received_ns"] != ""}

    def margin(self, event):
        if event["stamp"] not in self.margins:
            self.margins[event["stamp"]] = self.reference.margin(event)
        return self.margins[event["stamp"]]


def closest_margin(event, analyses):
    """The smallest margin of the message in any of the runs, as (ms, what changes), or None."""
    return min((m for a in analyses for m in [a.margin(event)] if m), default=None)


def explanation(event, analyses, band_ms):
    """(margin text, same-input gap text, explained by) for a message the runs disagree on."""
    margin = closest_margin(event, analyses)
    gap = min(a.reference.same_input_gap(event) for a in analyses)
    by = [name for name, holds in (("timing", margin and margin[0] <= band_ms),
                                   ("same input", gap <= SAME_INPUT_MS)) if holds]
    return (f"{margin[0]:g} ms: {margin[1]}" if margin else f"more than {MAX_SHIFT_MS:g} ms",
            f"{gap:.2f} ms", " and ".join(by) or "NOTHING")


def comparison_table(names, a, b, config):
    """Per velocity input and in all: the messages sent and forwarded by each of two runs."""
    forwarded = a.forwarded(), b.forwarded()
    rows = []
    for name in ["all"] + [i["name"] for i in config["topics"]]:
        sent = {e["stamp"] for e in a.script.velocity if name in ("all", e["input"])}
        x, y = forwarded[0] & sent, forwarded[1] & sent
        rows.append((name, len(sent), len(x), len(y), len(x & y), len(x - y), len(y - x)))
    return table(["input", "sent", *names, "both", f"{names[0]} only", f"{names[1]} only"], rows)


def difference_rows(script, analyses, stamps, band_ms):
    """One row per message of `stamps`: which runs forwarded it, its margin and what explains it."""
    events = {e["stamp"]: e for e in script.velocity}
    bursts = script.burst_stamps()
    return [(events[s]["value"], events[s]["input"], f"{script.second(s):.3f}",
             *("yes" if s in a.forwarded() else "no" for a in analyses.values()),
             "burst" if s in bursts else "", *explanation(events[s], analyses.values(), band_ms))
            for s in sorted(stamps)]


def listing(header, rows):
    text = table(header, rows[:MAX_LISTED])
    return text + (f"\n\nand {len(rows) - MAX_LISTED} more." if len(rows) > MAX_LISTED else "")


def explained_counts(rows):
    unexplained = [r for r in rows if r[-1] == "NOTHING"]
    return (f"{len(rows) - len(unexplained)} are explained by the timing or by a second message of the same "
            f"input; {len(unexplained)} are not"
            + (": values " + ", ".join(r[0] for r in unexplained[:30]) + (" and more" if len(unexplained) > 30 else "")
               if unexplained else "") + ".")


def against_rules(analyses, band_ms):
    """Per run: the messages the node forwarded or not as the rules say at the send times."""
    rows = []
    for label, a in analyses.items():
        wrong = [e for e in a.script.velocity if (e["stamp"] in a.forwarded()) != a.reference.verdict(e)]
        unexplained = sum(explanation(e, [a], band_ms)[2] == "NOTHING" for e in wrong)
        rows.append((label, len(a.script.velocity) - len(wrong),
                     sum(e["stamp"] not in a.forwarded() for e in wrong),
                     sum(e["stamp"] in a.forwarded() for e in wrong), unexplained))
    return table(["run", "as the rules say", "not forwarded, rules say yes", "forwarded, rules say no",
                  "of these, explained by nothing"], rows)


def script_summary(script, config):
    velocity = ", ".join(f"{sum(e['input'] == i['name'] for e in script.velocity)} {i['name']}"
                         for i in config["topics"])
    locks = ", ".join(f"{sum(e['input'] == i['name'] for e in script.events)} {i['name']}"
                      for i in config["locks"])
    return (f"The paced script has {len(script.velocity)} velocity messages ({velocity}), "
            f"{len(script.events) - len(script.velocity)} lock messages ({locks}), and "
            f"{len(script.burst_stamps()) // 2} pairs of velocity messages of two inputs less than 1 ms apart "
            f"(the generator makes 11 as bursts; the others come from the streams). A message is "
            f"*forwarded* when the output topic carries its value.")


def paced_section(work, config):
    runs = {(side, repeat): Analysis(work, config, side, "paced-repeat" if repeat else "paced")
            for side in SIDES for repeat in (False, True)}
    ros, hypha = runs[("ros", False)], runs[("hypha", False)]
    out = [script_summary(ros.script, config), "",
           "### ROS 1 against Hypha", "", comparison_table(("ROS 1", "Hypha"), ros, hypha, config), "",
           "### ROS 1 against Hypha, the repeat", "",
           comparison_table(("ROS 1", "Hypha"), runs[("ros", True)], runs[("hypha", True)], config), "",
           "### What one node does to itself", ""]
    events = {e["stamp"]: e for e in ros.script.velocity}
    own = []
    for side in SIDES:
        pair = [runs[(side, False)], runs[(side, True)]]
        out += [f"{SIDE_NAMES[side]}, the first run against its repeat:", "",
                comparison_table(("run", "repeat"), *pair, config), ""]
        own += [(side, events[s], closest_margin(events[s], pair),
                 min(a.reference.same_input_gap(events[s]) for a in pair))
                for s in pair[0].forwarded() ^ pair[1].forwarded()]
    band_ms = max((margin[0] for _, _, margin, _ in own if margin), default=0.0)
    timed = sum(margin is not None for _, _, margin, _ in own)
    queued = sum(margin is None and gap <= SAME_INPUT_MS for _, _, margin, gap in own)
    out += [f"{sum(side == 'ros' for side, *_ in own)} messages differ between the two ROS 1 runs and "
            f"{sum(side == 'hypha' for side, *_ in own)} between the two Hypha runs. {timed} of them have a "
            f"margin of at most {MAX_SHIFT_MS:g} ms, the largest {band_ms:g} ms: **the band is {band_ms:g} ms**. "
            f"{queued} have no margin and a second message of the same input within {SAME_INPUT_MS:g} ms; "
            f"{len(own) - timed - queued} have neither.", ""]
    analyses = {"ROS 1": ros, "ROS 1 repeat": runs[("ros", True)],
                "Hypha": hypha, "Hypha repeat": runs[("hypha", True)]}
    differing = {event["stamp"] for _, event, _, _ in own} | (ros.forwarded() ^ hypha.forwarded()) \
        | (runs[("ros", True)].forwarded() ^ runs[("hypha", True)].forwarded())
    rows = difference_rows(ros.script, analyses, differing, band_ms)
    out += [f"### Every message that differs in the paced runs ({len(rows)})", "",
            "A message is listed when two of the four runs disagree on it: the two ROS 1 runs, the two "
            "Hypha runs, or the ROS 1 and the Hypha run of one pair. *margin* is the smallest shift of the "
            "message, in any of the four runs, that changes what the rules of twist_mux decide at the times "
            f"that run sent its events (and what changes). *same input* is the time to the nearest message "
            f"of the same input in any run. A message is explained by the timing when its margin is not more "
            f"than the band, and by a second message of the same input when that is {SAME_INPUT_MS:g} ms or "
            "less away.", "",
            listing(["value", "input", "second", *analyses, "burst", "margin: what changes", "same input",
                     "explained by"], rows), "",
            explained_counts(rows), "",
            "Each run against the rules of twist_mux applied to the times at which that run sent its events "
            "(no shift):", "", against_rules(analyses, band_ms), ""]
    return out, band_ms


def full_section(work, config, band_ms):
    ros, hypha = Analysis(work, config, "ros", "full"), Analysis(work, config, "hypha", "full")
    rows = difference_rows(ros.script, {"ROS 1": ros, "Hypha": hypha}, ros.forwarded() ^ hypha.forwarded(), band_ms)
    out = [comparison_table(("ROS 1", "Hypha"), ros, hypha, config), "",
           f"{len(rows)} messages differ; {explained_counts(rows)}", "",
           "Each run against the rules of twist_mux applied to the times at which that run sent its events "
           "(no shift):", "", against_rules({"ROS 1": ros, "Hypha": hypha}, band_ms), ""]
    if rows:
        out += [listing(["value", "input", "second", "ROS 1", "Hypha", "burst", "margin: what changes",
                         "same input", "explained by"], rows), ""]
    return out


def traceability(analyses):
    rows = []
    for label, a in analyses.items():
        events = {e["stamp"]: e for e in a.script.velocity}
        forwarded = {s: r for s, r in a.run.rows.items() if r["t_received_ns"] != ""}
        rows.append((label, len(forwarded), sum(r["out_input"] != events[s]["index"] for s, r in forwarded.items()),
                     sum(int(r["outputs"]) > 1 for r in a.run.rows.values()),
                     sum(int(r["outputs"]) for s, r in a.run.rows.items() if s not in events),
                     a.probe_log))
    return ("Each output was matched to its message by `linear.x`; `linear.y` must be the input's index.\n\n"
            + table(["run", "outputs", "wrong `linear.y`", "messages output twice", "outputs of a lock row",
                     "probe.log"], rows))


def performance(runs, script):
    stats = {}
    for side, run in runs.items():
        rows = [run.rows[e["stamp"]] for e in script.velocity]
        sent = [int(r["t_sent_ns"]) for r in rows]
        received = [int(r["t_received_ns"]) for r in rows if r["t_received_ns"] != ""]
        latencies = sorted(int(r["t_received_ns"]) - int(r["t_sent_ns"]) for r in rows if r["t_received_ns"] != "")
        stats[side] = {
            "velocity messages sent": f"{len(sent)} ({rate_hz(sent):.1f} Hz)",
            "outputs": f"{len(received)} ({rate_hz(received):.1f} Hz)",
            "input to output, min": ms(latencies[0]),
            "input to output, median": ms(statistics.median(latencies)),
            "input to output, p99": ms(percentile(latencies, 0.99)),
            "input to output, worst": ms(latencies[-1]),
            "CPU of the node, mean": f"{run.cpu['mean']:.1f} % of one CPU",
            "CPU of the node, max of 1 s samples": f"{max(run.cpu['shares']):.1f} % of one CPU",
            "resident memory, mean": f"{statistics.mean(run.cpu['rss_mb']):.1f} MB",
            "resident memory, max": f"{max(run.cpu['rss_mb']):.1f} MB",
        }
    return table(["", *(SIDE_NAMES[s] for s in runs)], [(k, *(stats[s][k] for s in runs)) for k in stats[SIDES[0]]])


def main(work, params_path):
    work = Path(work)
    meta = read_meta(work / "meta.env")
    runs = {phase: {side: Run(work, side, phase) for side in SIDES} for phase in PHASES}
    with open(params_path, "rb") as f:
        params = tomllib.load(f)["param"]
    config = ros_values(params)

    preamble(meta, runs, params,
             f"Input: {meta['duration_s']} s of the same script of events (seed {meta['seed']}), the same file for "
             f"both sides: the fastest velocity input sends at {meta['paced_rate_hz']} Hz (the paced runs, the "
             f"second one a repeat) and at {meta['rate_hz']} Hz (the full run); the others send at a fraction.")
    paced, band_ms = paced_section(work, config)
    print("## Functional equivalence")
    print()
    print("### Paced runs, two of each side")
    print()
    print("\n".join(paced))
    print(f"### Full run, {meta['rate_hz']} Hz (as run)")
    print()
    print("\n".join(full_section(work, config, band_ms)))
    print(traceability({f"{SIDE_NAMES[s]} {p}": Analysis(work, config, s, p) for s in SIDES for p in PHASES}))
    print()
    for phase, title in (("paced", f"Paced run ({meta['paced_rate_hz']} Hz)"), ("full", f"Full run ({meta['rate_hz']} Hz)")):
        print(f"## Performance, {title}")
        print()
        print(performance(runs[phase], Script(work / f"input-{phase}.csv")))
        print()
        print("Node log (what the node itself printed):")
        print()
        print(node_logs(runs[phase]))
        print()
    print(METHOD)
    notes = Path(params_path).with_name("notes.md")
    if notes.exists():
        print(notes.read_text())


METHOD = """## Method and limits

- Six runs, one after the other, each alone in its container on the same cpuset: the paced run
  (the fastest velocity input at the paced rate), the paced run again, and the full run, for ROS 1
  and for Hypha. The paced run twice is what shows what one node does to itself: the same script,
  the same input file, the same binary, and the outputs still differ in the messages that sit at
  an edge. The full run is the performance measurement and is compared as run.
- The comparison configuration has a finite timeout on every velocity input (0.5 s, `silence_ms`
  500) and on the lock `pause`, and none on the other two locks. This avoids the three decisions
  of the port that differ from ROS (`timeout: 0.0` of a velocity input is 3600 s, priorities
  outside 0..255 are refused, an untimed lock has no `silence_ms`): see the parameter mapping and
  `reports/twist_mux.md`. The comparison does not test them. The Hypha node reads
  `compare/twist_mux/twist_mux.toml`, the production file with `silence_ms = 500` on `pause`.
- The probe replays the events of the input file on the monotonic clock. `t_sent` is taken just
  before the publish call, `t_received` on entering the callback of the output topic. An output is
  matched to its message by `linear.x` (the message's sequence number); `linear.y` carries its
  input index and must match (see the table above). The twist has no header stamp.
- Input to output time is `t_received - t_sent` of a forwarded message. It includes the probe's
  publish and receive work, the transport both ways (ROS 1: TCPROS over loopback; the probe's
  subscriber asks for `tcp_nodelay`, the node's subscribers do not; Hypha: iceoryx2 shared
  memory) and the node's step. It is not the node's step time.
- The ROS 1 probe is Python (`rospy`): serialisation, the GIL and TCPROS are in its cost. It
  sleeps until 0.3 ms before an event and waits in a loop for the rest, so under load it wakes late
  and then sends the events it owes one after the other. The Hypha probe is C++ and has one thread
  that sends and receives: a callback runs only inside `runFor`, which the probe calls while it
  waits and once more after each send, so a probe that is late for an event receives the outputs
  that came only when it next calls it. Both probes therefore add delay to a late event that is
  not the node's; the Hypha probe reports the frames its subscriber lost (`probe.log` in the
  table above).
- A *reference* applies the rules of twist_mux to the times at which each run sent its events
  (priority, expiry after the timeout, lock priority, an expired timed lock counts as locked,
  the first input of the list wins a tie) and gives the verdict for every message, and its
  margin: the smallest shift of that one message, up to 50 ms in steps of 0.5 ms, that changes
  the verdict. It uses send times, not receive times, so a message that the node saw a
  millisecond later than the probe sent it can differ from the reference by that millisecond:
  that is the margin. The reference is this report's reading of the rules, not the node.
- The band is the largest margin among the messages that one side forwards in one of its two paced
  runs and not in the other. A difference between the sides with a margin inside the band is a
  timing difference that the same node shows against itself; one with a second message of the
  same input within 2 ms is the queue of one of the ROS 1 subscribers (the port has none, see
  `reports/twist_mux.md`); any other is a finding.
- The node's CPU share and resident memory come from `/proc/<pid>/stat` and `/proc/<pid>/status`
  once a second during the `duration_s` seconds after the probe starts sending, by
  `compare/sample_process.sh`. `roscore` and the probe are not in the numbers. The ROS 1 node
  also runs the 1 Hz diagnostics timer that the port does not have (not ported: Hypha has no
  diagnostics publisher yet). The Hypha node prints one line to its console per velocity message
  (`HYPHA_LOG_DEBUG("Priority = {}")`), because the port's parameter file has no `[log]` table and the
  default level is `debug`: those lines (the node log line count above) and their cost are in the
  Hypha numbers. ROS 1 at its default level prints nothing per message.
- The nodes are not instrumented. The Hypha port is built Release; the ROS 1 binary is the
  one the package archive ships. Each run happens once, the paced run twice: there is no spread to
  quote besides that. The host's load is above; the Docker VM shares the machine.
"""

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
