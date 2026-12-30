"""The verdict of a soak run: reads the directory that soak.py wrote and writes report.json and report.md. Python 3.8, standard library.

The verdict is PASS only for a run that reached its planned end, whose data has no hole, and that met every limit. Whatever could not be judged is
a failure with its own reason. A reason has a kind:
  incomplete   the run did not reach its end
  data         something was not measured, so the check that needs it did not happen
  fault        a limit was not met
  host         the machine changed under the run (its clock was stepped, the kernel killed something): not a fault of the nodes, and no evidence for them

What is judged is in the methods of Judge, one for each subject; the limits and what each means are in LIMITS. Every time is the monotonic clock of
soak.py, which soak_probe reads too, so a step of the wall clock moves nothing. Only the crashes, exits and restarts of the warm-up count; its
memory, CPU, latency, drops and states do not.

A line of probe.jsonl:
  m, w, dt       the end of the window (monotonic s, wall s) and its length; late: ms the probe's own timer was late (a busy host)
  o.<topic>      OUTPUT_FIELDS: the messages, the longest gap between two sends in s (the open one at the end included), the messages the probe lost,
                 the latency from header.stamp to the send in ms (p50, p90, p99, max; null without a message) and the stamps from the future
  s.<node>       STATE_FIELDS: the ~/state messages, those that said WAITING and DEGRADED, and the counters of the last one, summed over its inputs
  why.<node>     what was wrong in ~/state, in words; only when something was
  pose           n (compared), un (no truth for the stamp), bad (not finite), xy and yaw [p50, p95, max] in m and degrees, z (max, m)
  tracks         f (frames compared), un, bad, extra (tracks without an object), switch (objects that changed their track), e [p50, p95, max] in m,
                 and for each of TRACK_CLASSES [truth objects, those without a track]
"""
import json
import math
import statistics
import traceback
from pathlib import Path

FORMAT = 1
RUNNER = "soak.py"
PROCESS_FIELDS = ["pid", "start", "utime", "stime", "threads", "fds", "rss_kb", "pss_kb", "uss_kb", "pss_shmem_kb", "hwm_kb", "anon_kb"]
LOG_FIELDS = ["errors", "warnings"]                                  # after them in a sample: the lines of the log so far, at ERROR or above and at WARN
REQUIRED_FIELDS = ["pid", "start", "utime", "stime", "threads", "fds", "anon_kb"]
COLUMN = {name: at for at, name in enumerate(PROCESS_FIELDS + LOG_FIELDS)}
OUTPUT_FIELDS = ["n", "gap_s", "lost", "p50", "p90", "p99", "max", "future"]
STATE_FIELDS = ["n", "waiting", "degraded", "dropped", "rejected", "undecodable", "log_dropped", "log_failed"]
MIN_SAMPLES = 10                                                     # after the warm-up; fewer give no verdict
HOLE = 1.5                                                           # periods between two samples; one lost sample is a hole
BUCKETS = 200                                                        # a memory curve is judged as this many medians
DAY = 86400.0
KIB_IN_MIB = 1024.0

# The limits: every key must be in the file (a check cannot be lost to a typing error); null switches a check off, and the report says so.
LIMITS = {
    "warmup_s": "what is not judged at the start",
    "window_s": "the span over which rates, tracks and latency are averaged before they are compared with a limit",
    "drift_period_s": "the first and the last span that drift compares, at most a third of what follows the warm-up each",
    "max_clock_step_s": "the wall clock against the monotonic clock, between two samples",
}
PROCESS_LIMITS = {
    # the memory of a process that is judged is its private memory (anonymous, swapped out or not): PSS moves when another process maps the same library
    "memory_mib_per_day": "the slope of the private memory",
    "memory_floor_mib": "growth over the judged span below which a slope is taken for noise",
    "memory_rise_mib": "private memory above its start at any time: a step, or a leak too short for a slope",
    "max_thread_rise": "threads above the start", "max_fd_rise": "open files above the start",
    "cpu_drift_ratio": "CPU of the last span over the first", "cpu_drift_floor_pct": "and at least this much more, in % of one CPU",
    "max_dropped": "messages lost by the inputs of ~/state after the warm-up", "max_rejected": "refused ones", "max_undecodable": "undecodable ones",
    "max_error_lines": "log lines at ERROR or FATAL after the warm-up",
    "max_not_usable": "~/state messages after the warm-up that say WAITING or DEGRADED",
    "watch_state": "false for a process without ~/state",
}
SHM_LIMITS = {"memory_mib_per_day": "of /dev/shm", "memory_floor_mib": "as for a process", "memory_rise_mib": "as for a process"}
OUTPUT_LIMITS = {
    "max_gap_s": "between two messages", "min_rate_hz": "in any window", "max_p99_ms": "latency, the median of its p99 in any window",
    "latency_drift_ratio": "p50 and p99 of the last span over the first", "latency_drift_floor_ms": "and at least this much more",
}
POSE_LIMITS = {"max_xy_m": "at any time", "max_z_m": "at any time", "max_yaw_deg": "at any time", "max_unchecked": "the part of the poses without a truth"}
TRACK_CLASSES = ["vehicle", "bicycle", "pedestrian"]
TRACK_LIMITS = {
    "max_missed_vehicle": "the part of the true vehicles without a track, in any window", "max_missed_bicycle": "of the bicycles",
    "max_missed_pedestrian": "of the people", "max_false_per_frame": "tracks without an object, in any window",
    "max_switched": "the part of the objects with a track that have another one than just before, in any window",
    "max_p95_m": "position error of the matched tracks, the median of its p95 in any window", "max_unchecked": "the part of the frames without a truth",
}


class BadLimits(Exception):
    """The limits file is not usable."""


def number(value):
    """The value if it is a finite number, else None: a NaN compares false with everything, and would pass"""
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return value


# ---- limits ---------------------------------------------------------------------------------------------------------------------------------------

def read_limits(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError) as error:
        raise BadLimits("%s: %s" % (path, error))


def _check_group(group, keys, where, partial=False):
    if not isinstance(group, dict):
        raise BadLimits("%s: a table is expected" % where)
    for key, value in group.items():
        if key not in keys:
            raise BadLimits("%s: unknown limit %s" % (where, key))
        if key == "watch_state":
            if not isinstance(value, bool):
                raise BadLimits("%s.%s: true or false" % (where, key))
        elif value is not None and (number(value) is None or value < 0):
            raise BadLimits("%s.%s: a number of 0 or more, or null for no check" % (where, key))
    missing = [key for key in keys if key not in group]
    if missing and not partial:
        raise BadLimits("%s: missing %s" % (where, ", ".join(missing)))


def check_limits(limits, names):
    """@raise BadLimits for whatever would silently leave something unjudged"""
    groups = ("process", "processes", "shm", "output", "outputs", "pose", "tracks")
    if not isinstance(limits, dict):
        raise BadLimits("limits: a table is expected")
    _check_group({k: v for k, v in limits.items() if k not in groups + ("calibrated", "note")}, LIMITS, "limits")
    if any(limits[key] is None for key in LIMITS) or limits["window_s"] == 0 or limits["drift_period_s"] == 0:
        raise BadLimits("limits: %s must be numbers, the spans above 0" % ", ".join(LIMITS))
    if not isinstance(limits.get("calibrated"), bool):
        raise BadLimits("limits: calibrated: true or false")
    missing = [group for group in groups if group not in limits]
    if missing:
        raise BadLimits("limits: missing %s" % ", ".join(missing))
    _check_group(limits["process"], PROCESS_LIMITS, "process")
    for name, own in limits["processes"].items():
        if name not in list(names) + [RUNNER]:
            raise BadLimits("processes.%s: not in the node list" % name)
        _check_group(own, PROCESS_LIMITS, "processes." + name, partial=True)
    _check_group(limits["shm"], SHM_LIMITS, "shm")
    _check_group(limits["output"], OUTPUT_LIMITS, "output", partial=True)
    if not isinstance(limits["outputs"], dict) or not limits["outputs"]:
        raise BadLimits("outputs: no output is listed")
    for topic, own in limits["outputs"].items():
        _check_group(own, OUTPUT_LIMITS, "outputs." + topic, partial=True)
        _check_group(dict(limits["output"], **own), OUTPUT_LIMITS, "outputs." + topic)
    for group, keys in (("pose", POSE_LIMITS), ("tracks", TRACK_LIMITS)):
        if limits[group] is not None:
            _check_group(limits[group], keys, group)


def process_limits(limits, name):
    return dict(limits["process"], **limits["processes"].get(name, {}))


def switched_off(limits):
    """The checks that a null (or watch_state false) switched off, for the report"""
    off = ["process." + k for k, v in limits["process"].items() if v is None or v is False]
    off += ["%s.%s" % (n, k) for n, own in limits["processes"].items() for k, v in own.items() if v is None or v is False]
    off += ["shm." + k for k, v in limits["shm"].items() if v is None]
    off += ["%s %s" % (t, k) for t, own in limits["outputs"].items() for k, v in dict(limits["output"], **own).items() if v is None]
    for group in ("pose", "tracks"):
        off += [group] if limits[group] is None else ["%s.%s" % (group, k) for k, v in limits[group].items() if v is None]
    return off


# ---- the curves -----------------------------------------------------------------------------------------------------------------------------------

def buckets(series, count=BUCKETS):
    """[(t, v)] -> at most `count` medians over equal spans: one odd sample moves nothing"""
    if len(series) <= count:
        return list(series)
    first, span = series[0][0], (series[-1][0] - series[0][0]) or 1.0
    groups = {}
    for t, v in series:
        groups.setdefault(min(count - 1, int((t - first) / span * count)), []).append((t, v))
    return [(statistics.median(t for t, _ in g), statistics.median(v for _, v in g)) for _, g in sorted(groups.items())]


def slope(points):
    """Theil-Sen: the median of the slopes of all pairs. Up to 29 % of the points may be anything."""
    pairs = [(b[1] - a[1]) / (b[0] - a[0]) for i, a in enumerate(points) for b in points[i + 1:] if b[0] > a[0]]
    return statistics.median(pairs) if pairs else 0.0


def curve(series):
    """What a memory curve did (values in MiB, time in s): its start and end, its highest level, the one step in it if a step is most of the
    change and no other comes near it, and the slopes per day without that step: of the whole and of the last third (a leak may begin late)."""
    points = buckets(series)
    count = len(points)
    wide = max(3, count // 20)
    levels = [v for _, v in points]
    start, end = statistics.median(levels[:wide]), statistics.median(levels[-wide:])
    smooth = [statistics.median(levels[max(0, i - 1):i + 2]) for i in range(count)]
    top = max(range(count), key=lambda i: smooth[i])
    jumps = [(statistics.median(levels[i:i + 5]) - statistics.median(levels[max(0, i - 5):i]), i) for i in range(3, count - 2)]
    step, at = max(jumps, key=lambda j: abs(j[0])) if jumps else (0.0, 0)
    # memory that follows the round of the city jumps up and down again and again: none of these is a step that stays
    again = max((abs(jump) for jump, i in jumps if abs(i - at) >= 5), default=0.0)
    if step == 0 or abs(step) < 0.6 * max(abs(end - start), smooth[top] - start) or again > 0.4 * abs(step):
        step, at = 0.0, None
    rest = points if at is None else [(t, v - step if i >= at else v) for i, (t, v) in enumerate(points)]
    third = rest[-max(3, count // 3):]
    return {
        "start": start, "end": end, "top": smooth[top], "top_t": points[top][0], "step": step, "step_t": points[at][0] if at is not None else None,
        "per_day": slope(rest) * DAY, "span_s": points[-1][0] - points[0][0],
        "late_per_day": slope(third) * DAY, "late_span_s": third[-1][0] - third[0][0],
    }


def first_and_last(series, period):
    """The medians of the first and of the last `period`, at most a third each"""
    begin, end = series[0][0], series[-1][0]
    period = min(period, (end - begin) / 3)
    return statistics.median(v for t, v in series if t <= begin + period), statistics.median(v for t, v in series if t >= end - period)


# ---- the data -------------------------------------------------------------------------------------------------------------------------------------

def read_lines(path):
    """-> (records, unreadable): the JSON objects of a file; a cut or broken line is counted, never skipped in silence"""
    records, unreadable = [], 0
    try:
        with open(str(path), "rb") as lines:
            for line in lines:
                try:
                    record = json.loads(line.decode("utf-8"))
                except ValueError:                                   # includes UnicodeDecodeError
                    record = None
                if isinstance(record, dict) and number(record.get("m")) is not None:
                    records.append(record)
                else:
                    unreadable += 1
    except OSError:
        pass
    return records, unreadable


class Judge:
    def __init__(self, directory, limits, names, meta):
        self.limits, self.names, self.meta = limits, names, meta
        self.began, self.period = meta["began_m"], meta["period_s"]
        self.samples, bad_samples = read_lines(directory / "samples.jsonl")
        self.events, bad_events = read_lines(directory / "events.jsonl")
        self.probe, bad_probe = read_lines(directory / "probe.jsonl")
        self.failures = []
        for name, bad in (("samples.jsonl", bad_samples), ("events.jsonl", bad_events), ("probe.jsonl", bad_probe)):
            if bad:
                self.fail("data", "data", name, "%d unreadable lines: a writer was cut off, or the disk is damaged" % bad)
        self.ended = next((e for e in self.events if e.get("e") == "end"), None)
        self.stopped = next((e["m"] for e in self.events if e.get("e") == "stop"), None)
        last = [r[-1]["m"] for r in (self.samples, self.events, self.probe) if r]
        self.end = self.stopped if self.stopped is not None else max(last + [self.began])
        self.warm = self.began + limits["warmup_s"]
        self.judged = [s for s in self.samples if s["m"] >= self.warm]
        # a window of the probe that began in the warm-up is not judged
        self.lines = [p for p in self.probe if number(p.get("dt")) is not None and p["m"] - p["dt"] >= self.warm - 1.0]
        # the last window is cut by the stop: too short to hold a ~/state or a comparison, so it is not asked for one
        self.whole = [p for p in self.lines if p["dt"] >= 0.5 * statistics.median(q["dt"] for q in self.lines)]
        self.host_trouble = []                                       # (m, text), in the order of time

    # -- reasons --

    def when(self, m):
        return "at %.2f h" % ((m - self.began) / 3600.0)

    def fail(self, kind, check, subject, reason, m=None):
        """`m`: when; the reason then also says what the host did at that time"""
        if m is not None:
            near = [text for t, text in self.host_trouble if abs(t - m) <= 2 * self.period]
            if near and kind != "host":
                reason += " (the host at that time: %s)" % "; ".join(sorted(set(near))[:3])
        self.failures.append({"kind": kind, "check": check, "subject": subject, "reason": reason, "at_h": None if m is None else round((m - self.began) / 3600.0, 3)})

    # -- the checks --

    def completeness(self):
        planned, had = self.meta["planned_s"], self.end - self.began
        span = "%s of %s" % (span_text(had), span_text(planned))
        if self.ended is None:
            self.fail("incomplete", "complete", "run", "the run has no end: soak.py is still running or died, or the host went down; the data covers %s" % span)
        elif self.ended.get("why") != "duration":
            self.fail("incomplete", "complete", "run", "the run was ended by %s after %s" % (self.ended.get("why"), span))
        elif had < planned - self.period:
            self.fail("incomplete", "complete", "run", "the run ended early, after %s" % span)
        elif self.stopped is None:
            self.fail("data", "data", "events.jsonl", "the run has an end and no stop: a line was lost")
        if self.ended is not None and self.ended.get("write_errors") != 0:
            self.fail("data", "data", "run", "%s writes failed (a full disk?)" % self.ended.get("write_errors"))
        if len(self.judged) < MIN_SAMPLES:
            self.fail("data", "data", "run", "%d samples after the warm-up of %s: at least %d are needed for a verdict" % (
                len(self.judged), span_text(self.limits["warmup_s"]), MIN_SAMPLES))

    def holes(self):
        times = [self.began] + [s["m"] for s in self.samples] + [self.end]
        self._holes("samples.jsonl", [(a, b) for a, b in zip(times, times[1:]) if b - a > HOLE * self.period])
        faults = [s for s in self.samples if s.get("fault")]
        if faults:
            self.fail("data", "data", "samples.jsonl", "%d samples failed, the first: %s" % (len(faults), faults[0]["fault"]), faults[0]["m"])
        if not self.lines:
            self.fail("data", "data", "probe.jsonl", "nothing from soak_probe after the warm-up: no output, latency, state, pose or track was checked")
            return
        dt = statistics.median(p["dt"] for p in self.lines)
        edges = [(self.warm, self.warm)] + [(p["m"] - p["dt"], p["m"]) for p in self.lines] + [(self.end, self.end)]
        allowed = [2.5 * dt] + [0.5 * dt] * (len(self.lines) - 1) + [1.5 * dt]
        self._holes("probe.jsonl", [(a[1], b[0]) for a, b, most in zip(edges, edges[1:], allowed) if b[0] - a[1] > most])

    def _holes(self, name, found):
        if found:
            worst = max(found, key=lambda h: h[1] - h[0])
            self.fail("data", "data", name, "%d holes, %s without data in all; the longest is %s" % (
                len(found), span_text(sum(b - a for a, b in found)), span_text(worst[1] - worst[0])), worst[0])

    def host(self):
        """First, for the notes: what the host did. -> the figures of the host"""
        cpus = self.meta["host"].get("cpus") or 1
        steps, busy, loads, temperatures, others = [], 0, [], [], []
        for a, b in zip(self.samples, self.samples[1:]):
            step = (b["w"] - b["m"]) - (a["w"] - a["m"])
            if not abs(step) <= self.limits["max_clock_step_s"]:
                steps.append((b["m"], step))
                self.host_trouble.append((b["m"], "the wall clock was stepped by %+.3f s" % step))
            before, after = a.get("h") or {}, b.get("h") or {}
            load = (after.get("load") or [None])[0]
            if load is not None:
                loads.append(load)
                if load > cpus:
                    self.host_trouble.append((b["m"], "load %.1f on %d CPUs" % (load, cpus)))
            if after.get("temp_c") is not None:
                temperatures.append(after["temp_c"])
            total, idle = (difference(before, after, k) for k in ("cpu_total", "cpu_idle"))
            if total and idle is not None:
                own = sum(self._ticks(a, b, name) or 0 for name in b["p"])
                other = max(0.0, 100.0 * cpus * (total - idle - own) / total)
                others.append(other)
                if other > 25.0 * cpus:
                    busy += 1
                    self.host_trouble.append((b["m"], "other processes used %.0f %% of a CPU, of %d00 %%" % (other, cpus)))
            killed = difference(before, after, "oom")
            if killed:
                self.fail("host", "oom", "host", "the kernel killed %d processes for lack of memory" % killed, b["m"])
                self.host_trouble.append((b["m"], "the kernel was out of memory"))
        after_warm = [s for s in steps if s[0] >= self.warm]
        if after_warm:
            worst = max(after_warm, key=lambda s: abs(s[1]))
            self.fail("host", "clock", "host", "the wall clock was stepped %d times, by up to %+.3f s (limit %s s): the nodes stamp with it, so latency and"
                      " pose near a step say nothing about them" % (len(after_warm), worst[1], self.limits["max_clock_step_s"]), worst[0])
        series = [(s["m"], s["h"]["shm_kb"] / KIB_IN_MIB) for s in self.judged if number((s.get("h") or {}).get("shm_kb")) is not None]
        shm = self.memory("/dev/shm", series, self.limits["shm"], len(self.judged))
        return {
            "clock_steps": len(steps), "largest_clock_step_s": max((s[1] for s in steps), key=abs, default=0.0), "load_1m_max": max(loads, default=None),
            "other_cpu_pct_median": statistics.median(others) if others else None, "busy_samples": busy, "temp_c_max": max(temperatures, default=None),
            "shm": shm, "sample_took_s_max": max((s.get("took") or 0 for s in self.samples), default=None),
            "mem_avail_mib_min": min((s["h"]["mem_avail_kb"] / KIB_IN_MIB for s in self.samples if (s.get("h") or {}).get("mem_avail_kb")), default=None),
        }

    @staticmethod
    def _ticks(a, b, name):
        """The CPU ticks of a process between two samples; None unless both have it, and it is the same process"""
        before, after = a["p"].get(name), b["p"].get(name)
        if not before or not after or before[COLUMN["start"]] != after[COLUMN["start"]]:
            return None
        values = [row[COLUMN[k]] for row in (before, after) for k in ("utime", "stime")]
        return None if any(v is None for v in values) else values[2] + values[3] - values[0] - values[1]

    def memory(self, name, series, limits, expected):
        """-> the figures of a memory curve; the reasons are recorded. `expected`: the samples that should have a value"""
        if len(series) < expected or not series:
            self.fail("data", "memory", name, "memory is missing in %d of %d samples" % (expected - len(series), expected))
        if len(series) < MIN_SAMPLES:
            return None
        found = curve(series)
        limit, floor, rise = (limits[k] for k in ("memory_mib_per_day", "memory_floor_mib", "memory_rise_mib"))
        leaks = []
        if limit is not None:
            for which, per_day, span in (("", found["per_day"], found["span_s"]), ("in the last third ", found["late_per_day"], found["late_span_s"])):
                grown = per_day * span / DAY
                if not (per_day <= limit or grown <= (floor or 0)):
                    leaks.append("%sgrows by %.2f MiB a day (limit %s), %.1f MiB in %s" % (which, per_day, limit, grown, span_text(span)))
            found["visible_mib_per_day"] = max(limit, (floor or 0) * DAY / max(found["span_s"], 1.0))
        if leaks:
            self.fail("fault", "leak", name, "memory " + leaks[0])
        above = found["top"] - found["start"]
        if rise is not None and not above <= rise and (found["step_t"] is not None or not leaks):
            stays = "and stayed" if found["end"] - found["start"] > 0.5 * above else "and fell back to %.1f MiB" % found["end"]
            how = "stepped up by %.1f MiB" % found["step"] if found["step"] > 0 else "rose by %.1f MiB" % above
            m = found["step_t"] if found["step"] > 0 else found["top_t"]
            self.fail("fault", "memory step", name, "memory %s %s, from %.1f MiB (limit %s MiB) %s" % (how, self.when(m), found["start"], rise, stays), m)
        return found

    def process(self, name):
        """-> the row of the report"""
        limits = process_limits(self.limits, name)
        row = {"status": "ran to the end"}
        exits = [e for e in self.events if e.get("e") == "exit" and e.get("name") == name]
        early = next((e for e in exits if not e.get("stopping")), None)
        if early:
            row["status"] = "exited %s: %s" % (self.when(early["m"]), exit_text(early))
            self.fail("fault", "exit", name, "exited %s: %s" % (self.when(early["m"]), exit_text(early)), early["m"])
        elif name != RUNNER and self.ended is not None:
            code = exits[0].get("code") if exits else None
            if [e for e in self.events if e.get("e") == "hung" and e.get("name") == name]:
                row["status"] = "did not stop"
                self.fail("fault", "exit", name, "did not stop at SIGTERM and was killed")
            elif code not in (0, -15):
                row["status"] = "failed at the stop"
                self.fail("fault", "exit", name, "failed while it was stopped: %s" % (exit_text(exits[0]) if exits else "its exit was not seen"))
        elif self.ended is None:
            row["status"] = "end not seen"
        until = early["m"] if early else self.end
        # a sample of the last moment before an exit may have found the process gone
        rows = [(s["m"], s["p"].get(name)) for s in self.samples if s["m"] <= (until - 2.0 if early else until)]
        absent = [m for m, v in rows if not v or any(number(v[COLUMN[f]]) is None for f in REQUIRED_FIELDS)]
        if absent or not (rows or early):                            # one that exited before the first sample has its reason already
            self.fail("data", "data", name, "not measured in %d of %d samples" % (len(absent), len(rows)), absent[0] if absent else None)
        rows = [(m, v) for m, v in rows if v]
        for (_, a), (m, b) in zip(rows, rows[1:]):
            if a[COLUMN["pid"]] != b[COLUMN["pid"]] or a[COLUMN["start"]] != b[COLUMN["start"]]:
                self.fail("fault", "restart", name, "restarted %s: pid %s became %s" % (self.when(m), a[COLUMN["pid"]], b[COLUMN["pid"]]), m)
                row["status"] = "restarted"
                break
        judged = [(m, v) for m, v in rows if m >= self.warm]
        series = [(m, v[COLUMN["anon_kb"]] / KIB_IN_MIB) for m, v in judged if number(v[COLUMN["anon_kb"]]) is not None]
        row["memory"] = self.memory(name, series, limits, len(judged)) if judged else None
        row["pss_mib"] = next((v[COLUMN["pss_kb"]] / KIB_IN_MIB for _, v in reversed(rows) if number(v[COLUMN["pss_kb"]]) is not None), None)
        row["peak_rss_mib"] = max((v[COLUMN["hwm_kb"]] / KIB_IN_MIB for _, v in rows if number(v[COLUMN["hwm_kb"]]) is not None), default=None)
        for field, key, text in (("threads", "max_thread_rise", "threads"), ("fds", "max_fd_rise", "open files")):
            counts = [(m, v[COLUMN[field]]) for m, v in judged if number(v[COLUMN[field]]) is not None]
            if len(counts) < MIN_SAMPLES:
                continue
            first, last = first_and_last(counts, self.limits["drift_period_s"])
            row[field] = [first, last]
            if limits[key] is not None and not last - first <= limits[key]:
                self.fail("fault", text, name, "%s grew from %d to %d (limit %+d)" % (text, first, last, limits[key]))
        self._cpu(name, limits, row, judged)
        errors = [v[COLUMN["errors"]] for _, v in judged]
        before = [v[COLUMN["errors"]] for m, v in rows if m < self.warm]
        row["error_lines"] = errors[-1] - (before or errors)[-1 if before else 0] if errors else None
        if errors and limits["max_error_lines"] is not None and not row["error_lines"] <= limits["max_error_lines"]:
            lines = [e for e in self.events if e.get("e") == "log" and e.get("name") == name and e["m"] >= self.warm]
            self.fail("fault", "log", name, "%d log lines at ERROR after the warm-up%s" % (
                row["error_lines"], ", the first: %s" % lines[0].get("line") if lines else ""), lines[0]["m"] if lines else None)
        return row

    def _cpu(self, name, limits, row, judged):
        series = []
        for (at, a), (m, b) in zip(judged, judged[1:]):
            ticks = self._ticks({"p": {name: a}}, {"p": {name: b}}, name)
            if ticks is not None and m > at:
                series.append((m, 100.0 * ticks / self.meta["host"]["clk_tck"] / (m - at)))
        if len(series) < MIN_SAMPLES - 1:
            return
        first, last = first_and_last(series, self.limits["drift_period_s"])
        row["cpu_pct"] = [first, last]
        ratio, floor = limits["cpu_drift_ratio"], limits["cpu_drift_floor_pct"]
        if ratio is not None and not (last <= ratio * first or last - first <= (floor or 0)):
            self.fail("fault", "cpu drift", name, "CPU went from %.1f %% to %.1f %% of a core (limit: %s times)" % (first, last, ratio))

    def windows(self):
        """The lines of the probe in groups of window_s"""
        groups, group, length = [], [], 0.0
        for line in self.lines:
            group.append(line)
            length += line["dt"]
            if length >= self.limits["window_s"] - 1.0:
                groups.append(group)
                group, length = [], 0.0
        if group and not groups:
            groups.append(group)
        elif group:
            groups[-1] = groups[-1] + group                          # a short rest is no window of its own
        return groups

    def output(self, topic, groups):
        limits = dict(self.limits["output"], **self.limits["outputs"][topic])
        rows = [(p["m"], p["dt"], fields((p.get("o") or {}).get(topic), OUTPUT_FIELDS)) for p in self.lines]
        absent = [m for m, _, v in rows if v is None or number(v["n"]) is None or number(v["gap_s"]) is None]
        if absent:
            self.fail("data", "output", topic, "not in %d of %d lines of the probe: is it in the probe's config?" % (len(absent), len(rows)), absent[0])
        rows = [(m, dt, v) for m, dt, v in rows if v is not None and number(v["n"]) is not None and number(v["gap_s"]) is not None]
        if not rows:
            return None
        worst = max(rows, key=lambda r: r[2]["gap_s"])
        row = {"messages": sum(v["n"] for _, _, v in rows), "rate_hz": sum(v["n"] for _, _, v in rows) / sum(dt for _, dt, _ in rows),
               "longest_gap_s": worst[2]["gap_s"], "lost_by_probe": rows[-1][2]["lost"]}
        if row["messages"] == 0:
            self.fail("fault", "silent output", topic, "no message in the whole run", rows[0][0])
            return row
        if limits["max_gap_s"] is not None and not worst[2]["gap_s"] <= limits["max_gap_s"]:
            over = [r for r in rows if not r[2]["gap_s"] <= limits["max_gap_s"]]
            self.fail("fault", "silent output", topic, "silent for %.2f s %s (limit %s s); too long a gap in %d of %d minutes, the first %s" % (
                worst[2]["gap_s"], self.when(worst[0]), limits["max_gap_s"], len(over), len(rows), self.when(over[0][0])), worst[0])
        rates = []
        for group in groups:
            counts = [fields((p.get("o") or {}).get(topic), OUTPUT_FIELDS) for p in group]
            rates.append((sum(number(c["n"]) or 0 for c in counts if c) / sum(p["dt"] for p in group), group[-1]["m"]))
        row["lowest_rate_hz"], low_at = min(rates)
        if limits["min_rate_hz"] is not None and not row["lowest_rate_hz"] >= limits["min_rate_hz"]:
            self.fail("fault", "rate", topic, "%.2f messages a second %s (limit %s)" % (row["lowest_rate_hz"], self.when(low_at), limits["min_rate_hz"]), low_at)
        if row["lost_by_probe"] - rows[0][2]["lost"]:
            self.fail("data", "output", topic, "the probe lost %d messages: its figures of this output have holes" % (row["lost_by_probe"] - rows[0][2]["lost"]))
        self._latency(topic, limits, row, rows, groups)
        return row

    def _latency(self, topic, limits, row, rows, groups):
        if limits["max_p99_ms"] is None and limits["latency_drift_ratio"] is None:
            return
        for key in ("p50", "p99"):
            series = [(m, v[key]) for m, _, v in rows if number(v[key]) is not None]
            if len(series) < MIN_SAMPLES - 1:
                self.fail("data", "latency", topic, "%d minutes have a latency: too few to judge it" % len(series))
                return
            first, last = first_and_last(series, self.limits["drift_period_s"])
            row[key + "_ms"] = [first, last]
            ratio, floor = limits["latency_drift_ratio"], limits["latency_drift_floor_ms"]
            if ratio is not None and not (last <= ratio * first or last - first <= (floor or 0)):
                self.fail("fault", "latency drift", topic, "latency %s went from %.2f to %.2f ms (limit: %s times)" % (key, first, last, ratio))
        future = sum(number(v["future"]) or 0 for _, _, v in rows)
        if future:
            row["stamps_from_the_future"] = future
            self.fail("fault", "latency", topic, "%d messages are stamped later than they were sent: their latency is not in the figures" % future)
        if limits["max_p99_ms"] is not None:
            worst, at = self._worst(groups, lambda p: (fields((p.get("o") or {}).get(topic), OUTPUT_FIELDS) or {}).get("p99"))
            row["worst_window_p99_ms"] = worst
            if not worst <= limits["max_p99_ms"]:
                self.fail("fault", "latency", topic, "latency p99 was %.1f ms %s (limit %s ms)" % (worst, self.when(at), limits["max_p99_ms"]), at)

    @staticmethod
    def _worst(groups, value):
        """The highest median of a window, and when: over the windows that have a value"""
        found = []
        for group in groups:
            values = [v for v in (number(value(p)) for p in group) if v is not None]
            if values:
                found.append((statistics.median(values), group[-1]["m"]))
        return max(found) if found else (math.nan, None)             # a NaN meets no limit

    def state(self, name, row):
        """What ~/state said: silence, lost inputs, a state that is not usable, a failing check"""
        limits = process_limits(self.limits, name)
        if not limits["watch_state"]:
            row["state"] = "not watched"
            return
        rows = [(p["m"], fields((p.get("s") or {}).get(name), STATE_FIELDS)) for p in self.lines]
        whole = {p["m"] for p in self.whole}
        silent = [m for m, v in rows if m in whole and (v is None or not number(v["n"]))]
        seen = any(v and v["n"] for _, v in rows)
        if silent:
            self.fail("fault" if seen else "data", "state", name, "no ~/state in %d of %d minutes, the first %s: it hangs, or the probe does not watch it" % (
                len(silent), len(whole), self.when(silent[0])), silent[0])
        rows = [(m, v) for m, v in rows if v is not None]
        if not seen:
            row["state"] = "never seen"
            return
        # the counters at the end of the warm-up: the last line that is not judged, else the first one that is
        early = [fields((p.get("s") or {}).get(name), STATE_FIELDS) for p in self.probe if p["m"] < self.lines[0]["m"]]
        early = [v for v in early if v is not None]
        base = early[-1] if early else rows[0][1]
        for field, key, text in (("dropped", "max_dropped", "lost"), ("rejected", "max_rejected", "refused"), ("undecodable", "max_undecodable", "could not decode")):
            values = [(m, number(v[field])) for m, v in rows]
            if any(v is None for _, v in values) or number(base[field]) is None:
                self.fail("data", "drops", name, "~/state came without its counter of %s inputs" % field)
                continue
            falls = [m for (_, a), (m, b) in zip([(0, base[field])] + values, values) if b < a]
            if falls:
                self.fail("fault", "restart", name, "the counter of %s inputs fell %s: the node started again" % (field, self.when(falls[0])), falls[0])
            more = values[-1][1] - base[field]
            row[field] = more
            if limits[key] is not None and not more <= limits[key]:
                m = next((m for m, v in values if v - base[field] > limits[key]), values[-1][0])
                self.fail("fault", "drops", name, "%s %d messages of its inputs after the warm-up (limit %d), the first %s%s" % (
                    text, more, limits[key], self.when(m), self.why(name, m)), m)
        bad = [(m, v) for m, v in rows if v["waiting"] or v["degraded"]]
        count = sum(v["waiting"] + v["degraded"] for _, v in bad)
        row["state"] = "usable" if not bad else "not usable in %d of %d reports" % (count, sum(v["n"] for _, v in rows))
        if limits["max_not_usable"] is not None and not count <= limits["max_not_usable"]:
            m, v = bad[0]
            self.fail("fault", "state", name, "%s, the first %s: %s%s" % (row["state"], self.when(m), "DEGRADED" if v["degraded"] else "WAITING", self.why(name, m)), m)

    def why(self, name, m):
        texts = next(((p.get("why") or {}).get(name) for p in self.lines if p["m"] == m), None)
        return ": " + "; ".join(str(t) for t in texts) if texts else ""

    def pose(self):
        return self._truth("pose", "n", lambda row, limits, groups, lines: [
            (key, unit, text, max(((number(pick(p)) if number(pick(p)) is not None else math.inf), p["m"]) for p in lines), limits[limit])
            for key, unit, text, limit, pick in (
                ("xy_m", "m", "horizontal error", "max_xy_m", lambda p: at(p["pose"].get("xy"), 2)),
                ("z_m", "m", "height error", "max_z_m", lambda p: p["pose"].get("z")),
                ("yaw_deg", "degrees", "heading error", "max_yaw_deg", lambda p: at(p["pose"].get("yaw"), 2)))])

    def tracks(self):
        def figures(row, limits, groups, lines):
            usable = {id(p) for p in lines}
            windows = [([p["tracks"] for p in group if id(p) in usable], group[-1]["m"]) for group in groups]
            def total(rows, key, index=None):
                return sum(number(r.get(key) if index is None else at(r.get(key), index)) or 0 for r in rows)
            def worst(part, whole):
                return max((part(rows) / whole(rows) if whole(rows) else 0.0, m) for rows, m in windows)
            everything = [p["tracks"] for p in lines]
            seen = [c for c in TRACK_CLASSES if total(everything, c, 0)]
            for c in TRACK_CLASSES:
                row["true_" + c] = total(everything, c, 0)
            if not seen:
                self.fail("data", "tracks", "tracks", "the truth held no object: the tracker was not checked")
                return []
            matched = [p for p in lines if number(at(p["tracks"].get("e"), 1)) is not None]
            row["error_p50_m"] = statistics.median(p["tracks"]["e"][0] for p in matched) if matched else None
            return [
                ("missed_" + c, "of the objects", "objects of class %s without a track" % c,
                 worst(lambda rows, c=c: total(rows, c, 1), lambda rows, c=c: total(rows, c, 0)), limits["max_missed_" + c]) for c in seen
            ] + [
                ("false_per_frame", "a frame", "tracks without an object", worst(lambda rows: total(rows, "extra"), lambda rows: total(rows, "f")), limits["max_false_per_frame"]),
                ("switched", "of the objects", "objects that changed their track",
                 worst(lambda rows: total(rows, "switch"), lambda rows: sum(total(rows, c, 0) - total(rows, c, 1) for c in TRACK_CLASSES)), limits["max_switched"]),
                ("error_p95_m", "m", "position error p95",
                 self._worst(groups, lambda p: at((p.get("tracks") or {}).get("e"), 1)) if matched else (math.nan, None), limits["max_p95_m"])]
        return self._truth("tracks", "f", figures)

    def _truth(self, group, count, figures):
        """The estimate against the simulator's truth: missing or unchecked minutes, values that are not finite, and the worst figures"""
        limits = self.limits[group]
        if limits is None:
            return None
        def compares(p):
            return isinstance(p.get(group), dict) and bool(number(p[group].get(count)))
        lines = [p for p in self.lines if compares(p)]
        silent = [p["m"] for p in self.whole if not compares(p)]
        if silent:
            self.fail("data", group, group, "nothing was compared with the truth in %d of %d minutes, the first %s" % (len(silent), len(self.whole), self.when(silent[0])), silent[0])
        if not lines:
            return None
        compared, unchecked, bad = (sum(number(p[group].get(k)) or 0 for p in lines) for k in (count, "un", "bad"))
        row = {"compared": compared, "unchecked": unchecked, "not_finite": bad}
        if bad:
            first = next(p["m"] for p in lines if p[group].get("bad"))
            self.fail("fault", group, group, "%d values are not finite, the first %s" % (bad, self.when(first)), first)
        if limits["max_unchecked"] is not None and not unchecked / (compared + unchecked) <= limits["max_unchecked"]:
            self.fail("data", group, group, "%.1f %% had no truth for their stamp (limit %.1f %%)" % (100.0 * unchecked / (compared + unchecked), 100.0 * limits["max_unchecked"]))
        for key, unit, text, (worst, m), limit in figures(row, limits, self.windows(), lines):
            row[key] = worst if math.isfinite(worst) else None
            if limit is not None and not worst <= limit:
                self.fail("fault", group, group, "%s of %.3g %s%s (limit %s)" % (text, worst, unit, "" if m is None else " " + self.when(m), limit), m)
        return row

    def __call__(self):
        self.completeness()
        host = self.host()
        self.holes()
        for name in sorted(set(self.names) - {e.get("name") for e in self.events if e.get("e") == "start" or (e.get("e") == "exit" and e.get("code") is None)}):
            self.fail("fault", "exit", name, "was never started, or the line that says so was lost")
        rows = {name: self.process(name) for name in self.names + [RUNNER]}
        groups = self.windows()
        outputs = {}
        if self.lines:
            for name in self.names:
                self.state(name, rows[name])
            outputs = {topic: self.output(topic, groups) for topic in self.limits["outputs"]}
        pose, tracks = (self.pose(), self.tracks()) if self.lines else (None, None)
        order = ["incomplete", "fault", "data", "host"]
        self.failures.sort(key=lambda f: (order.index(f["kind"]), f["at_h"] if f["at_h"] is not None else 0.0))
        return {
            "format": FORMAT, "verdict": "FAIL" if self.failures else "PASS", "calibrated": self.limits["calibrated"], "complete": self.ended is not None and self.ended.get("why") == "duration",
            "planned_s": self.meta["planned_s"], "covered_s": self.end - self.began, "warmup_s": self.limits["warmup_s"], "failures": self.failures,
            "switched_off": switched_off(self.limits), "processes": rows, "outputs": outputs, "pose": pose, "tracks": tracks, "host": dict(self.meta["host"], **host),
            "data": {"samples": len(self.samples), "probe_lines": len(self.probe)},
        }


def at(values, index):
    return values[index] if isinstance(values, list) and len(values) > index else None


def fields(values, names):
    """A row of the probe as a table; None when it is not the row that the format says"""
    return dict(zip(names, values)) if isinstance(values, list) and len(values) == len(names) else None


def difference(before, after, key):
    a, b = number(before.get(key)), number(after.get(key))
    return None if a is None or b is None else b - a


def exit_text(event):
    code = event.get("code")
    if code is None:
        return "it could not be started (%s)" % event.get("why")
    if code == -9:
        return "killed by SIGKILL, which soak.py did not send (the kernel for lack of memory, or somebody)"
    return "killed by signal %d" % -code if code < 0 else "exit code %d" % code


def span_text(seconds):
    for unit, size in (("d", 86400.0), ("h", 3600.0), ("min", 60.0)):
        if seconds >= 1.5 * size:
            return "%.1f %s" % (seconds / size, unit)
    return "%.1f s" % seconds


# ---- the report -----------------------------------------------------------------------------------------------------------------------------------

def refused(reason):
    """The report of a directory that does not even say what was planned"""
    return {"format": FORMAT, "verdict": "FAIL", "complete": False, "failures": [{"kind": "data", "check": "data", "subject": "run", "reason": reason, "at_h": None}]}


def report(directory, limits=None):
    """Judge `directory`, write report.json and report.md there. -> the content of report.json"""
    directory = Path(directory)
    try:
        meta = json.loads((directory / "meta.json").read_text())
        names = [n["name"] for n in meta["nodes"]]
        usable = meta["format"] == FORMAT and all(number(meta[k]) is not None for k in ("began_m", "planned_s", "period_s")) and meta["host"]["clk_tck"] > 0
    except (OSError, ValueError, KeyError, TypeError) as error:
        meta, usable, reason = None, False, "meta.json is not usable (%r): the run did not start, or its directory is damaged" % (error,)
    else:
        reason = "meta.json is not of format %d" % FORMAT
    if usable:
        given = limits is not None
        try:
            limits = limits if given else read_limits(directory / "limits.json")
            check_limits(limits, names)
        except BadLimits as error:
            if given:
                raise
            usable, reason = False, "the limits of the run are not usable: %s" % error
    try:
        result = Judge(directory, limits, names, meta)() if usable else refused(reason)
    except Exception as error:                                       # data of a shape that nobody foresaw: no verdict is a failure, with a report
        place = traceback.extract_tb(error.__traceback__)[-1]
        result = refused("the data could not be judged: %r in %s, line %d" % (error, place.name, place.lineno))
    result["bytes"] = sum(p.stat().st_size for p in directory.rglob("*") if p.is_file() and p.name not in ("report.json", "report.md"))
    for name, text in (("report.json", json.dumps(result, indent=1) + "\n"), ("report.md", markdown(result))):
        (directory / (name + ".new")).write_text(text)
        (directory / (name + ".new")).replace(directory / name)
    return result


def _text(value, digits=1):
    if value is None:
        return "-"
    if isinstance(value, list):
        return " to ".join(_text(v, digits) for v in value)
    return "%.*f" % (digits, value) if isinstance(value, float) else str(value)


def _table(head, rows):
    return ["| %s |" % " | ".join(head), "|%s" % ("---|" * len(head))] + ["| %s |" % " | ".join(str(c).replace("|", "/") for c in row) for row in rows] + [""]


def markdown(result):
    lines = ["# Soak: %s" % result["verdict"], ""]
    if "processes" in result:
        lines.append("%s of %s planned; the first %s are the warm-up. Limits: %s." % (
            span_text(result["covered_s"]), span_text(result["planned_s"]), span_text(result["warmup_s"]),
            "calibrated" if result["calibrated"] else "starting values, NOT calibrated on this target"))
    lines += ["", "## Reasons", ""]
    lines += ["- %s, %s, %s: %s" % (f["kind"], f["check"], f["subject"], " ".join(f["reason"].split())) for f in result["failures"]] or ["None: every limit was met."]
    lines.append("")
    if "processes" not in result:
        return "\n".join(lines)
    if result["switched_off"]:
        lines += ["Checks that the limits switch off: %s." % ", ".join(result["switched_off"]), ""]
    rows = []
    for name, row in result["processes"].items():
        memory = row.get("memory") or {}
        rows.append([name, row["status"], _text([memory.get("start"), memory.get("end")]), _text(memory.get("per_day"), 2), _text(memory.get("visible_mib_per_day"), 2),
                     _text(row.get("pss_mib")), _text(row.get("peak_rss_mib")), _text(row.get("cpu_pct")), _text(row.get("threads"), 0), _text(row.get("fds"), 0), row.get("state", "-"),
                     " / ".join(_text(row.get(k)) for k in ("dropped", "rejected", "undecodable")), _text(row.get("error_lines"))])
    lines += ["## Processes", "", "Memory in MiB; private: what the process alone holds, which is judged; PSS: with its part of what it shares, at the end. A leak smaller than the column says cannot be told from noise in a run of this length.", ""]
    lines += _table(["process", "status", "private", "MiB a day", "smallest leak seen", "PSS", "peak RSS", "CPU % of a core", "threads", "files", "state", "inputs lost / refused / undecodable", "ERROR lines"], rows)
    lines += ["## Outputs", ""] + _table(
        ["topic", "messages", "rate Hz", "lowest rate", "longest gap s", "latency p50 ms", "latency p99 ms"],
        [[t] + ([_text(o.get("messages")), _text(o.get("rate_hz")), _text(o.get("lowest_rate_hz")), _text(o.get("longest_gap_s"), 2), _text(o.get("p50_ms"), 2), _text(o.get("p99_ms"), 2)]
                if o else ["-"] * 6) for t, o in result["outputs"].items()])
    lines += ["## Against the truth, worst values", ""] + _table(["what", "figure", "value"], [
        [group, key, _text(value, 3)] for group in ("pose", "tracks") for key, value in (result[group] or {"compared": None}).items()])
    lines += ["## Host", ""] + _table(["what", "value"], [[k, _text(v, 2)] for k, v in result["host"].items() if k != "shm"])
    shm = result["host"].get("shm") or {}
    lines += ["/dev/shm: %s MiB, %s MiB a day. Data: %.1f MiB, %d samples, %d lines of the probe." % (
        _text([shm.get("start"), shm.get("end")]), _text(shm.get("per_day"), 2), result["bytes"] / 2.0**20, result["data"]["samples"], result["data"]["probe_lines"]), ""]
    return "\n".join(lines)
