#!/usr/bin/env python3
"""The report of a series of the Autoware comparison (hypha, ros2-composable, ros2-multiprocess): validity of every run, the figures, the equal-work checks.

    report.py <series dir> [--params-table FILE | --no-params-table] > report.md      (also writes <series dir>/results.json)
    report.py --check-run <series dir> <run dir name> <layout>      the reasons that make this run invalid on its own (no `count`: that needs all runs), one per line; exit 0 if none, 3 if any, 2 on usage or a crash

<series dir> is what scripts/compare-autoware.sh writes: meta.env, runs.tsv and one directory per run (see run_stack.sh for what a run directory holds).

What is measured, and how (the rulings of the comparison):
- The window of the stack's work is the `start` snapshot (just before the player starts) to the `tail` snapshot (TAIL_S, 3 s by default, after the player exits).
  Stack totals are sums over the processes of role `node`; the launcher, a helper, the player and the recorder are reported apart and never in the stack total.
- Memory: the headline is the sum over the nodes of the PSS (mean over the points of the window and peak). The container's anon + shmem (which includes the launcher and
  the recorder), the file cache, memory.peak of the cgroup and the kernel socket buffers (/proc/net/sockstat; the VM charges no kernel memory to the cgroup) are context.
  A PSS that was not readable is `n/a`, never 0. A point at which a stack node is not alive is `n/a` for the sums.
- A run whose host load gate or VM load gate timed out is flagged; the VM's load 1/5/15 at the gate is in the table of runs, the load during the window is context only.
- A run is INVALID (listed with the reason, never hidden, left out of every median) when: the exit code is not 0; the container was throttled; a process of the
  container was not listed (unlisted.txt); a ros2 daemon was running at the end; the page cache was not dropped; the stack was not ready before the player started
  (`not_ready`); on ROS 2 a parameter of the files did not reach its node (`params`, verify_params.py); a node, the launcher or the recorder was gone at the tail
  (`gone`); an output topic has no message; an output count differs by more than 1 % from the median over all runs of all layouts that are not invalid for another
  reason; a node dropped an input (node logs, and on Hypha the `dropped` counters of ~/state in the recording); or a file that these checks need is missing.
- A run whose host load gate timed out is FLAGGED ("host loaded"). Medians are over the valid runs; where a layout has 3 or more that are valid and not flagged,
  over those only.
- Ratios are ros2-composable / hypha and ros2-multiprocess / hypha, so above 1 means ROS 2 uses more; below 1 Hypha uses more, which the report says.

results.json: layouts.<layout>.{runs[], median, min, max, n_used, basis}, equal_work, invalid[], meta.
"""
from __future__ import annotations

import argparse
import bisect
import itertools
import json
import math
import re
import statistics
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bags  # noqa: E402

CLK_TCK = 100                      # USER_HZ: the unit of utime and stime in /proc/<pid>/stat, 100 on every Linux the containers run on
MIB = 1024 * 1024
LAYOUTS = ("hypha", "composable", "multiprocess")
ROS2 = ("composable", "multiprocess")
LABEL = {"hypha": "hypha", "composable": "ros2-composable", "multiprocess": "ros2-multiprocess"}
STACK_ROLES = ("node",)
COUNT_TOLERANCE = 0.01
MIN_CLEAN_RUNS = 3
MIN_PEAK_INTERVAL_S = 0.5          # the start snapshot and the first sample are a few ms apart: no rate over such a pair
MAX_INTERPOLATION_GAP_S = 0.2

# The metrics of the headline: (label, path in the metrics, digits, note)
HEADLINE = [
    ("CPU seconds of the stack (start to tail)", "stack.cpu_s", 1),
    ("mean CPU of the stack, % of one CPU", "stack.cpu_mean_pct", 1),
    ("peak CPU of the stack over a sampling interval (about 1 s), % of one CPU", "stack.cpu_peak_pct", 0),
    ("memory: PSS sum of the nodes, mean over the window, MiB", "stack.pss_mean_mib", 1),
    ("memory: PSS sum of the nodes, peak, MiB", "stack.pss_peak_mib", 1),
    ("RSS sum of the nodes, mean, MiB (counts a shared page in every process)", "stack.rss_mean_mib", 1),
    ("voluntary context switches per second", "stack.vol_per_s", 0),
    ("involuntary context switches per second", "stack.invol_per_s", 0),
    ("context switches per second, both", "stack.ctx_per_s", 0),
    ("threads of the nodes at tail", "stack.threads_tail", 0),
    ("context: memory of the container (incl. launcher and recorder): anon + shmem at tail, MiB", "container.anon_shmem_tail_mib", 1),
    ("context: kernel socket buffers (TCP + UDP `mem` of /proc/net/sockstat) over the baseline before the container, peak, MiB (VM-wide counter, not in the cgroup)", "container.sock_mem_peak_mib", 1),
    ("context: container CPU seconds (everything in the cgroup)", "container.cpu_s", 1),
    ("context: /proc/stat ctxt per second (VM-wide)", "container.ctxt_per_s", 0),
]

SCOPE_ROWS = [
    ("CPU seconds", "cpu_s", 1),
    ("mean CPU, % of one CPU", "cpu_mean_pct", 1),
    ("peak CPU over a sampling interval (about 1 s), % of one CPU", "cpu_peak_pct", 0),
    ("PSS sum, mean, MiB", "pss_mean_mib", 1),
    ("PSS sum, peak, MiB", "pss_peak_mib", 1),
    ("of which PSS of shared memory, mean, MiB", "pss_shmem_mean_mib", 1),
    ("USS sum (private pages only), mean, MiB", "uss_mean_mib", 1),
    ("RSS sum, mean, MiB", "rss_mean_mib", 1),
    ("RSS sum, peak, MiB", "rss_peak_mib", 1),
    ("voluntary context switches per second", "vol_per_s", 0),
    ("involuntary context switches per second", "invol_per_s", 0),
    ("threads at tail", "threads_tail", 0),
    ("threads, most during the window", "threads_max", 0),
]

CONTAINER_ROWS = [
    ("CPU seconds (cpu.stat usage_usec)", "cpu_s", 1),
    ("mean CPU, % of one CPU", "cpu_mean_pct", 1),
    ("of which user, seconds", "cpu_user_s", 1),
    ("of which system, seconds", "cpu_system_s", 1),
    ("nr_throttled, largest", "nr_throttled", 0),
    ("memory anon at tail, MiB", "anon_tail_mib", 1),
    ("memory shmem at tail, MiB", "shmem_tail_mib", 1),
    ("memory anon + shmem at tail, MiB (the container, incl. launcher and recorder)", "anon_shmem_tail_mib", 1),
    ("memory anon + shmem, peak over the window, MiB", "anon_shmem_peak_mib", 1),
    ("kernel memory charged to the cgroup at tail (memory.stat sock + kernel + slab), MiB", "kernel_charged_tail_mib", 1),
    ("kernel stacks at tail (memory.stat kernel_stack), MiB", "kernel_stack_tail_mib", 2),
    ("kernel socket buffers, TCP + UDP `mem` of /proc/net/sockstat: baseline read before the container started, MiB (VM-wide counter)", "sock_mem_baseline_mib", 1),
    ("kernel socket buffers: peak over the window above the baseline, MiB (VM-wide counter)", "sock_mem_peak_mib", 1),
    ("kernel socket buffers: mean over the window above the baseline, MiB (VM-wide counter)", "sock_mem_mean_mib", 1),
    ("UDP sockets in use at tail (the container's network namespace)", "udp_sockets_tail", 0),
    ("IP fragment reassembly memory, peak, MiB (the container's network namespace)", "frag_memory_peak_mib", 2),
    ("context: file cache at tail, MiB (not comparable between sides)", "file_tail_mib", 1),
    ("context: memory.current at tail, MiB", "memory_current_tail_mib", 1),
    ("context: memory.peak at tail, MiB (includes file cache and the start-up)", "memory_peak_tail_mib", 1),
    ("context: /dev/shm used, largest, MiB", "dev_shm_used_peak_mib", 1),
    ("/proc/stat ctxt per second (VM-wide)", "ctxt_per_s", 0),
    ("/proc/stat steal over the window, s (VM-wide; 0 where the hypervisor does not report it)", "steal_s", 2),
    ("/proc/stat steal, % of the VM's CPU time over the window", "steal_pct_of_vm_cpu", 3),
    ("context: load average, 1 min, mean over the window (VM-wide: includes what the stack itself adds)", "load1_mean", 2),
    ("context: load average, 1 min, at tail (VM-wide)", "load1_tail", 2),
    ("context: load average, 5 min, at tail (VM-wide)", "load5_tail", 2),
    ("context: load average, 15 min, at tail (VM-wide)", "load15_tail", 2),
]

STARTUP_ROWS = [
    ("time to ready (launch to every node in the graph and both outputs advertised and recorded), s", "time_to_ready_s", 1),
    ("ready to the start of the player (the ready snapshot, the settle, the start snapshot), s", "ready_to_play_s", 1),
    ("CPU the nodes had used at ready, s (since they started)", "cpu_at_ready_s", 2),
    ("CPU the launcher had used at ready, s", "launcher_cpu_at_ready_s", 2),
    ("CPU the nodes had used when the window starts (ready + settle), s", "cpu_at_start_s", 2),
    ("PSS sum of the nodes at ready, MiB", "pss_at_ready_mib", 1),
    ("USS sum of the nodes at ready, MiB", "uss_at_ready_mib", 1),
    ("RSS sum of the nodes at ready, MiB", "rss_at_ready_mib", 1),
    ("context: container anon + shmem at ready, MiB", "anon_shmem_at_ready_mib", 1),
    ("context: container memory.peak at ready, MiB (the start-up peak, file cache included)", "memory_peak_at_ready_mib", 1),
]

NODE_COLUMNS = [("CPU s", "cpu_s", 1), ("mean CPU %", "cpu_mean_pct", 1), ("PSS mean MiB", "pss_mean_mib", 1), ("PSS peak MiB", "pss_peak_mib", 1),
                ("RSS mean MiB", "rss_mean_mib", 1), ("vol/s", "vol_per_s", 0), ("invol/s", "invol_per_s", 0), ("threads", "threads_tail", 0)]


# --------------------------------------------------------------------------------------------------------------------------------------------
# small readers

def read_text(path: Path):
    try:
        return Path(path).read_text()
    except OSError:
        return None


def read_env(path: Path):
    """key=value lines -> dict (None when the file is missing)"""
    text = read_text(path)
    if text is None:
        return None
    result = {}
    for line in text.splitlines():
        key, sep, value = line.partition("=")
        if sep and key.strip() and not key.startswith("#"):
            result[key.strip()] = value.strip()
    return result


def read_jsonl(path: Path):
    text = read_text(path)
    if text is None:
        return None
    rows = []
    for line in text.splitlines():
        if line.strip():
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue  # a line cut by the end of the run
    return rows


def read_pids_file(path: Path):
    """-> [(name, pid, role, [hosted nodes])]"""
    result = []
    for line in (read_text(path) or "").splitlines():
        fields = line.split()
        if len(fields) < 3 or fields[0].startswith("#"):
            continue
        hosted = fields[3].split(",") if len(fields) > 3 and fields[3] != "-" else []
        result.append((fields[0], fields[1], fields[2], hosted))
    return result


def read_runs_tsv(path: Path):
    text = read_text(path)
    if text is None:
        return None
    lines = [line for line in text.splitlines() if line.strip()]
    if not lines:
        return []
    header = lines[0].split("\t")
    return [dict(zip(header, line.split("\t"))) for line in lines[1:]]


def num(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def mean(values):
    return sum(values) / len(values) if values else None


def total(values):
    """sum, or None when any of the values is None (a missing reading is not 0)"""
    return None if any(v is None for v in values) else sum(values)


def median_of(values):
    values = [v for v in values if v is not None]
    return statistics.median(values) if values else None


# --------------------------------------------------------------------------------------------------------------------------------------------
# the points of a window

def proc(point, name):
    p = point["processes"].get(name)
    return p if p and p.get("alive") else None


def reading(point, name, field):
    p = proc(point, name)
    return None if p is None else p.get(field)


def ticks(point, name):
    p = proc(point, name)
    if p is None or p.get("utime") is None or p.get("stime") is None:
        return None
    return p["utime"] + p["stime"]


def window_points(snapshots, samples):
    """-> (points sorted by time from start to tail, start, end, tail) or None when a snapshot is missing"""
    by_label = {}
    for snap in snapshots or []:
        by_label[snap.get("label")] = snap
    if "start" not in by_label or "tail" not in by_label:
        return None
    start, tail = by_label["start"], by_label["tail"]
    points = [start, tail] + ([by_label["end"]] if "end" in by_label else [])
    for sample in samples or []:
        if start["t"] <= sample["t"] <= tail["t"]:
            points.append(sample)
    points.sort(key=lambda p: p["t"])
    return points, start, by_label.get("end"), tail


def last_alive(points, name):
    for point in reversed(points):
        if proc(point, name) is not None:
            return point
    return None


def scope_metrics(names, points, start, window_s, late_ok=()):
    """The figures of the processes `names` over the window; None when there is none of them. `late_ok` are the names that may be absent from the start
    snapshot and then count from 0 (the player, which starts after it); any other process that is absent has no baseline and its cumulative figures are None."""
    if not names:
        return None
    final_point = {name: last_alive(points, name) for name in names}

    def cumulative(point, name, field):
        return ticks(point, name) if field == "ticks" else reading(point, name, field)

    def delta(field):
        """sum over the names of (last reading - reading at the start) of a cumulative field. A process of `late_ok` that is not in the start snapshot counts
        from 0; any other that is absent from it, or was there and unreadable, has no baseline, and the sum is None."""
        parts = []
        for name in names:
            final = final_point[name]
            if final is None:
                return None
            after = cumulative(final, name, field)
            if name not in start["processes"]:
                before = 0 if name in late_ok else None
            else:
                before = cumulative(start, name, field)
            parts.append(None if after is None or before is None else after - before)
        return total(parts)

    # Only a process of `late_ok` (the player: it is gone at the end and tail points) may be absent from a point. Any other process that is not alive at a point
    # is not left out silently: the point is n/a for the sums, `points_n_a` counts those points and `dead` names the processes (load_run turns them into `gone`).
    dead = {}
    for point in points:
        for name in names:
            if name not in late_ok and proc(point, name) is None:
                dead[name] = dead.get(name, 0) + 1
    complete = [point for point in points if not any(name not in late_ok and proc(point, name) is None for name in names)]

    def per_point(field):
        """the sum over the processes at each point at which every process but a `late_ok` one is alive; a point with a process that is alive and has no reading
        (null PSS) is left out too (not counted as 0)"""
        out = []
        for point in complete:
            alive = [name for name in names if proc(point, name) is not None]
            if alive:
                out.append(total([reading(point, name, field) for name in alive]))
        return [v for v in out if v is not None]

    cpu_ticks = delta("ticks")
    vol, invol = delta("voluntary_ctxt_switches"), delta("nonvoluntary_ctxt_switches")
    peaks = []
    for a, b in zip(points, points[1:]):
        dt = b["t"] - a["t"]
        if dt < MIN_PEAK_INTERVAL_S:
            continue
        ta, tb = total([ticks(a, n) for n in names]), total([ticks(b, n) for n in names])  # only a pair in which every process is alive
        if ta is not None and tb is not None:
            peaks.append((tb - ta) / CLK_TCK / dt * 100)
    pss, rss, shm, uss = per_point("pss_kb"), per_point("rss_kb"), per_point("pss_shmem_kb"), per_point("uss_kb")
    threads_tail = total([reading(final_point[n], n, "threads") if final_point[n] is not None else None for n in names])
    threads_all = per_point("threads")
    return {
        "processes": len(names),
        "cpu_s": None if cpu_ticks is None else cpu_ticks / CLK_TCK,
        "cpu_mean_pct": None if cpu_ticks is None else cpu_ticks / CLK_TCK / window_s * 100,
        "cpu_peak_pct": max(peaks) if peaks else None,
        "pss_mean_mib": None if not pss else mean(pss) / 1024,
        "pss_peak_mib": None if not pss else max(pss) / 1024,
        "pss_shmem_mean_mib": None if not shm else mean(shm) / 1024,
        "uss_mean_mib": None if not uss else mean(uss) / 1024,
        "rss_mean_mib": None if not rss else mean(rss) / 1024,
        "rss_peak_mib": None if not rss else max(rss) / 1024,
        "vol_per_s": None if vol is None else vol / window_s,
        "invol_per_s": None if invol is None else invol / window_s,
        "ctx_per_s": None if vol is None or invol is None else (vol + invol) / window_s,
        "threads_tail": threads_tail,
        "threads_max": max(threads_all) if threads_all else None,
        "points_n_a": len(points) - len(complete),
        "dead": sorted(dead),
    }


def startup_metrics(snapshots, events, by_role):
    """What it took to bring the stack up, before the window: time to ready (run_stack.sh's own clock), and at the `ready` snapshot the CPU the nodes (and the
    launcher) had used since they started, their PSS, USS and RSS, and the container's memory.peak (the start-up peak, file cache included: context). Also the CPU
    used by the time of the `start` snapshot (ready + the settle). A reading that is not there is None."""
    by_label = {s.get("label"): s for s in snapshots or []}
    ready, start = by_label.get("ready"), by_label.get("start")
    nodes, launcher = sorted(by_role.get("node", [])), sorted(by_role.get("launcher", []))

    def cpu(point, names):
        if point is None or not names:
            return None
        value = total([ticks(point, n) for n in names])
        return None if value is None else value / CLK_TCK

    def memory(point, field):
        if point is None or not nodes:
            return None
        value = total([reading(point, n, field) for n in nodes])
        return None if value is None else value / 1024

    def container(point, key):
        value = None if point is None else point["container"].get(key)
        return None if value is None else value / MIB
    anon_shmem = None if ready is None else total([ready["container"].get("mem_anon"), ready["container"].get("mem_shmem")])
    t_ready, t_play = num(events.get("t_ready")), num(events.get("t_play_start"))
    return {
        "time_to_ready_s": num(events.get("time_to_ready_s")),
        "ready_to_play_s": None if t_ready is None or t_play is None else t_play - t_ready,
        "cpu_at_ready_s": cpu(ready, nodes),
        "launcher_cpu_at_ready_s": cpu(ready, launcher),
        "cpu_at_start_s": cpu(start, nodes),
        "pss_at_ready_mib": memory(ready, "pss_kb"),
        "uss_at_ready_mib": memory(ready, "uss_kb"),
        "rss_at_ready_mib": memory(ready, "rss_kb"),
        "anon_shmem_at_ready_mib": None if anon_shmem is None else anon_shmem / MIB,
        "memory_peak_at_ready_mib": container(ready, "memory_peak"),
    }


def thread_drops(points, names):
    """Processes whose thread count fell between two points of the window: the context switches of the exited threads are lost with them."""
    result = {}
    for name in names:
        previous = None
        for point in points:
            threads = reading(point, name, "threads")
            if threads is None:
                continue
            if previous is not None and threads < previous:
                entry = result.setdefault(name, {"drops": 0, "from": previous, "to": threads})
                entry["drops"] += 1
                if previous - threads > entry["from"] - entry["to"]:
                    entry["from"], entry["to"] = previous, threads
            previous = threads
    return result


def sock_pages(sockstat):
    """TCP + UDP `mem` pages of a sockstat (the kernel's protocol-wide counters); None when either is not there"""
    if not sockstat:
        return None
    return total([sockstat.get("tcp_mem_pages"), sockstat.get("udp_mem_pages")])


def parse_sockstat_baseline(text):
    """The /proc/net/sockstat that a fresh container read before the run's container started -> TCP + UDP `mem` pages, None when a line or a number is missing"""
    mem = {}
    for line in (text or "").splitlines():
        name, _, rest = line.partition(":")
        fields = rest.split()
        values = dict(zip(fields[0::2], fields[1::2]))
        if name in ("TCP", "UDP") and (values.get("mem") or "").isdigit():
            mem[name] = int(values["mem"])
    return total([mem.get("TCP"), mem.get("UDP")])


def container_metrics(points, start, tail, window_s, baseline_pages=None):
    def c(point, key):
        return point["container"].get(key)

    def diff(key):
        a, b = c(start, key), c(tail, key)
        return None if a is None or b is None else b - a

    def mib(value):
        return None if value is None else value / MIB

    usage = diff("cpu_usage_usec")
    user, system = diff("cpu_user_usec"), diff("cpu_system_usec")
    ctxt = diff("ctxt")
    throttled = [c(p, "nr_throttled") for p in points if c(p, "nr_throttled") is not None]
    anon, shmem = c(tail, "mem_anon"), c(tail, "mem_shmem")
    pairs = [total([c(p, "mem_anon"), c(p, "mem_shmem")]) for p in points]
    pairs = [v for v in pairs if v is not None]
    load1 = [c(p, "loadavg")[0] for p in points if c(p, "loadavg")]
    shm_used = []
    for p in points:
        entry = (c(p, "shm") or {}).get("/dev/shm")
        if entry and entry.get("used_kb") is not None:
            shm_used.append(entry["used_kb"] / 1024)
    steal, cpu_total = diff("cpu_steal_ticks"), diff("cpu_total_ticks")
    kernel = [c(tail, k) for k in ("mem_sock", "mem_kernel", "mem_slab")]
    kernel_charged = None if all(v is None for v in kernel) else sum(v for v in kernel if v is not None)
    pages = [sock_pages(c(p, "sockstat")) for p in points]
    page_size = (c(tail, "sockstat") or {}).get("page_size")
    pages_seen = [v for v in pages if v is not None]
    # the figure is the absolute counter at each point of the window minus the baseline read before the container started; nothing is clamped
    over = [] if baseline_pages is None else [v - baseline_pages for v in pages_seen]

    def pages_mib(n):
        return None if n is None or not page_size else n * page_size / MIB
    udp_tail = [(c(tail, "sockstat") or {}).get(k) for k in ("udp_inuse", "udp6_inuse")]
    frag = [(c(p, "sockstat") or {}).get("frag_memory_bytes") for p in points]
    frag = [v for v in frag if v is not None]
    return {
        "cpu_s": None if usage is None else usage / 1e6,
        "cpu_mean_pct": None if usage is None else usage / 1e6 / window_s * 100,
        "steal_s": None if steal is None else steal / CLK_TCK,
        "steal_pct_of_vm_cpu": None if steal is None or not cpu_total else steal / cpu_total * 100,
        "kernel_charged_tail_mib": mib(kernel_charged),
        "kernel_stack_tail_mib": mib(c(tail, "mem_kernel_stack")),
        "sock_mem_baseline_mib": pages_mib(baseline_pages),
        "sock_mem_peak_mib": pages_mib(max(over)) if over else None,
        "sock_mem_mean_mib": pages_mib(mean(over)) if over else None,
        "udp_sockets_tail": None if all(v is None for v in udp_tail) else sum(v for v in udp_tail if v is not None),
        "frag_memory_peak_mib": mib(max(frag)) if frag else None,
        "cpu_user_s": None if user is None else user / 1e6,
        "cpu_system_s": None if system is None else system / 1e6,
        "nr_throttled": max(throttled) if throttled else None,
        "anon_tail_mib": mib(anon),
        "shmem_tail_mib": mib(shmem),
        "anon_shmem_tail_mib": mib(total([anon, shmem])),
        "anon_shmem_peak_mib": mib(max(pairs)) if pairs else None,
        "file_tail_mib": mib(c(tail, "mem_file")),
        "memory_current_tail_mib": mib(c(tail, "memory_current")),
        "memory_peak_tail_mib": mib(c(tail, "memory_peak")),
        "dev_shm_used_peak_mib": max(shm_used) if shm_used else None,
        "ctxt_per_s": None if ctxt is None else ctxt / window_s,
        "load1_mean": mean(load1),
        "load1_tail": c(tail, "loadavg")[0] if c(tail, "loadavg") else None,
        "load5_tail": c(tail, "loadavg")[1] if c(tail, "loadavg") else None,
        "load15_tail": c(tail, "loadavg")[2] if c(tail, "loadavg") else None,
    }


# --------------------------------------------------------------------------------------------------------------------------------------------
# one run

DROP_WORDS = re.compile(r"\b(lost|dropped|dropping|overflow(?:ed)?)\b", re.I)
LEVEL = re.compile(r"\[(WARN|WARNING|ERROR|FATAL)\]", re.I)


SIM_STAMP = re.compile(r"\[sim (\d+(?:\.\d+)?)\]")
EKF_ACTIVATED = re.compile(r"\[isuzu_initializer\] the EKF is activated")
EKF_STAGING_DROP = re.compile(r"\[ekf_localizer\].*staging queue", re.I)


def ekf_activation_time(run_dir: Path):
    """The sim time (the `[sim <s>]` stamp) of the line `the EKF is activated` in node-logs/isuzu_initializer.log; None when the log or the line is not there."""
    for line in (read_text(run_dir / "node-logs" / "isuzu_initializer.log") or "").splitlines():
        if EKF_ACTIVATED.search(line):
            stamp = SIM_STAMP.search(line)
            if stamp:
                return float(stamp.group(1))
    return None


def dropped_input_lines(run_dir: Path, layout: str):
    """Lines of the node logs that report a lost or dropped input. Best effort: a ROS 2 subscriber has no counter, so only what a node says in its log is found; on
    Hypha the `dropped` counters of each node's last `~/state` message in the recording are the other source (state_findings). One line is not counted on Hypha: a drop
    of a staging queue of `ekf_localizer` stamped (`[sim <s>]`) before the sim time at which `isuzu_initializer` logged `the EKF is activated`, because the EKF's
    `activate()` empties its staging queues, so what was dropped before it cannot change the output. Without that activation line (or on ROS 2) every line counts as before."""
    found = []
    activated = ekf_activation_time(run_dir) if layout == "hypha" else None
    logs = [run_dir / "node-logs" / "launch.log"] if layout != "hypha" else sorted((run_dir / "node-logs").glob("*.log"))
    for log in logs:
        if log.name in ("player.log", "recorder.log", "sampler.log"):
            continue
        for line in (read_text(log) or "").splitlines():
            if LEVEL.search(line) and DROP_WORDS.search(line):
                if activated is not None and EKF_STAGING_DROP.search(line):
                    stamp = SIM_STAMP.search(line)
                    if stamp and float(stamp.group(1)) < activated:
                        continue
                found.append(f"{log.name}: {line.strip()[:200]}")
    return found


POOL = re.compile(r"topic '([^']+)': a full publisher pool takes (\d+) bytes of the (\d+) bytes of /dev/shm")


def shm_pool_warnings(run_dir: Path):
    """[(topic, pool bytes, /dev/shm bytes)] that Hypha's nodes warn about: a reservation, not touched memory"""
    found = set()
    for log in sorted((run_dir / "node-logs").glob("*.log")):
        for m in POOL.finditer(read_text(log) or ""):
            found.add((m.group(1), int(m.group(2)), int(m.group(3))))
    return sorted(found)


def parse_player_counts(run_dir: Path):
    """Hypha's `hypha play` prints `'<topic>' published N messages`: the inputs of the run (None for ROS 2: the player prints no counts)."""
    text = read_text(run_dir / "node-logs" / "player.log") or ""
    counts = {m.group(1): int(m.group(2)) for m in re.finditer(r"'([^']+)' published (\d+) messages", text)}
    return counts or None


def state_findings(run, states, nodes, reason):
    """Hypha: the `dropped` counters of the last ~/state of each node (in the recording of the run). An input with a dropped sample makes the run invalid; a node with no
    state in the recording is named (its counters are unread), and a recording with no state at all is a missing file."""
    run["state_dropped"] = [{"node": node, "topic": i["topic"], "dropped": i["dropped"]}
                            for node, state in sorted(states.items()) for i in state["inputs"] if i["dropped"] > 0]
    run["state_silent"] = sorted(n for n in nodes if n not in states)
    run["states_read"] = len(states)
    if not states:
        reason("missing", "the recording holds no ~/state of any node: the dropped counters are unread")
        return
    if run["state_dropped"]:
        first = run["state_dropped"][0]
        reason("dropped_input", f"~/state of {first['node']} reports {first['dropped']} dropped sample(s) of {first['topic']} "
                                f"({len(run['state_dropped'])} input(s) with drops)")
    if run["state_silent"]:
        run["flags"].append(f"no ~/state in the recording from {', '.join(run['state_silent'])}: their dropped counters are unread")


def load_run(series: Path, layout: str, name: str, round_no, attempt, row: dict | None = None):
    """Everything a run directory tells, with its validity checks that need no other run. -> (run dict for results.json, outputs for the equal-work part)"""
    run_dir = series / name
    reasons = []

    def reason(code, text):
        reasons.append({"code": code, "text": text})

    run = {"layout": layout, "round": round_no, "attempt": attempt, "dir": name, "reasons": reasons, "flags": [], "flagged": False,
           "position": int(row["position"]) if row and (row.get("position") or "").isdigit() else None}
    run["state_dropped"], run["state_silent"], run["states_read"] = None, None, None
    host_text = read_text(run_dir / "host_load.txt")
    host = read_env(run_dir / "host_load.txt") or {}
    gate = host.get("gate") or (row or {}).get("load_gate")
    vm_gate = host.get("vm_gate") or (row or {}).get("vm_gate")
    run["host"] = {"load1_before": num(host.get("load1")), "load1_after": num(host.get("load1_after")), "load5_before": num(host.get("load5")),
                   "load15_before": num(host.get("load15")), "gate": gate,
                   "waited_s": num(host.get("waited_s")), "limit": num(host.get("limit")),
                   "vm_load1": num(host.get("vm_load1")), "vm_load5": num(host.get("vm_load5")), "vm_load15": num(host.get("vm_load15")),
                   "vm_gate": vm_gate, "vm_waited_s": num(host.get("vm_waited_s")), "vm_limit": num(host.get("vm_limit")),
                   "hold": host.get("hold")}
    if host_text is None and gate is None:
        reason("missing", "host_load.txt is missing: the host load of the run is unknown")
    run["flagged"] = gate == "timeout" or vm_gate in ("timeout", "unknown")

    exit_text = read_text(run_dir / "exit_code")
    run["exit_code"] = int(exit_text.strip()) if exit_text and exit_text.strip().lstrip("-").isdigit() else None
    if run["exit_code"] is None:
        reason("missing", "exit_code is missing")
    elif run["exit_code"] != 0:
        reason("exit_code", f"exit code {run['exit_code']}")

    events = read_env(run_dir / "events.env")
    if events is None:
        reason("missing", "events.env is missing")
        events = {}
    run["events"] = {k: events.get(k) for k in ("t_play_start", "t_play_end", "window_s", "player_rc", "status", "ready", "time_to_ready_s", "settle_s",
                                                 "tail_s", "perf_available", "params_check")}
    if events.get("daemon_at_end"):
        reason("daemon_at_end", "a ros2 daemon was running at the end of the run (a helper process nobody planned for)")
    if events and events.get("ready") is None:
        reason("missing", "events.env has no `ready`: whether the stack was up before the player started is unknown")
    elif events.get("ready") == "0":
        reason("not_ready", f"the stack was not ready (every node in the graph, both outputs advertised and recorded) {events.get('ready_timeout_s', 'n/a')} s after the launch: "
                            "the player started on a stack that was still coming up (ready.txt)")
    if layout != "hypha" and events:
        check = events.get("params_check")
        if check is None:
            reason("missing", "events.env has no `params_check`: verify_params.py did not run, so the parameters on the nodes are unchecked")
        elif check != "ok":
            failing = [line.strip() for line in (read_text(run_dir / "verify_params.txt") or "").splitlines() if line.startswith("FAIL") or line.startswith("       ")]
            reason("params", "a parameter of the files did not reach its node with its value (verify_params.txt): " + ("; ".join(failing[:3])[:300] or "no detail"))

    unlisted = read_text(run_dir / "unlisted.txt")
    if unlisted is None:
        reason("missing", "unlisted.txt is missing: processes nobody measured cannot be ruled out")
        run["unlisted"] = None
    else:
        run["unlisted"] = [line for line in unlisted.splitlines() if line.strip()]
        if run["unlisted"]:
            reason("unlisted", f"{len(run['unlisted'])} process(es) of the container are not measured: {run['unlisted'][0].strip()[:120]}")

    cache = read_text(run_dir / "drop_caches.txt")
    run["cache_dropped"] = None if cache is None else ("cache_dropped=yes" in cache)
    if cache is None:
        reason("missing", "drop_caches.txt is missing: the page cache of the run is unknown")
    elif not run["cache_dropped"]:
        reason("cache", "the page cache of the VM was not dropped before the run (cache_dropped=no)")

    samples = read_jsonl(run_dir / "samples.jsonl")
    snapshots = read_jsonl(run_dir / "snapshots.jsonl")
    pids = read_pids_file(run_dir / "pids.txt")
    roles = {n: r for n, _, r, _ in pids}
    hosted = {n: h for n, _, _, h in pids if h}
    run["roles"], run["hosted"] = roles, hosted
    window = window_points(snapshots, samples) if snapshots is not None else None
    run["throttled"] = None
    if window is None:
        reason("missing", "samples.jsonl or snapshots.jsonl is missing, or has no start and tail snapshot")
        run["metrics"] = None
    else:
        points, start, end, tail = window
        window_s = tail["t"] - start["t"]
        run["window_s"] = window_s
        run["player_window_s"] = num(events.get("window_s"))
        allp = [p for p in (samples or [])] + [p for p in snapshots]
        run["throttled"] = max([p["container"]["nr_throttled"] for p in allp if p["container"].get("nr_throttled") is not None], default=None)
        if run["throttled"] is None:
            reason("missing", "nr_throttled is not in any sample")
        elif run["throttled"] > 0:
            reason("throttled", f"nr_throttled {run['throttled']}: the container was CPU throttled")
        by_role = {}
        for n, r in roles.items():
            by_role.setdefault(r, []).append(n)
        late_ok = set(by_role.get("player", []))  # the player starts after the start snapshot: its counters start at 0
        # any other process that is not in the start snapshot (or not readable there) would bring its start-up into the window
        for n, r in sorted(roles.items()):
            if r in ("sampler", "player"):
                continue
            if proc(start, n) is None:
                if r in ("node", "launcher"):
                    reason("missing", f"{r} {n} is not in the start snapshot (or not readable there): its start-up would count in the window")
                else:
                    run["flags"].append(f"{r} {n} is not in the start snapshot: its figures are n/a")
        metrics = {"stack": scope_metrics(sorted(by_role.get("node", [])), points, start, window_s)}
        for role in ("launcher", "helper", "player", "recorder"):
            metrics[role] = scope_metrics(sorted(by_role.get(role, [])), points, start, window_s, late_ok)
        everything = [n for n, r in roles.items() if r in ("node", "launcher", "helper", "player", "recorder")]
        metrics["everything"] = scope_metrics(sorted(everything), points, start, window_s, late_ok)
        baseline_text = read_text(run_dir / "sockstat_baseline.txt")
        baseline = parse_sockstat_baseline(baseline_text)
        if baseline is None:
            run["flags"].append("no sockstat baseline from before the container started: the socket-buffer figures are n/a")
        metrics["container"] = container_metrics(points, start, tail, window_s, baseline)
        metrics["nodes"] = {n: scope_metrics([n], points, start, window_s) for n in sorted(by_role.get("node", []))}
        run["metrics"] = metrics
        drops = thread_drops(points, [n for n, r in roles.items() if r != "sampler"])
        run["thread_drops"] = drops
        for n, d in sorted(drops.items()):
            run["flags"].append(f"threads of {n} ({roles[n]}) fell from {d['from']} to {d['to']} ({d['drops']} time(s)): its context switches are a lower bound")
        metrics["startup"] = startup_metrics(snapshots, events, by_role)
        gone_at_tail = sorted(n for n, r in roles.items() if r in ("node", "launcher", "recorder") and proc(tail, n) is None)
        gone_file = [line.strip() for line in (read_text(run_dir / "gone.txt") or "").splitlines() if line.strip()]
        # a node, the launcher or the recorder that is not alive at a point of the window (after the start snapshot) is gone too, whether or not it is back or
        # unreadable at the tail: the sums over that point are n/a (scope_metrics) and that must show as a reason, not only as a shorter list of points
        gone_in_window = sorted(n for n, r in roles.items() if r in ("node", "launcher", "recorder") and proc(start, n) is not None
                                and any(p["t"] > start["t"] and proc(p, n) is None for p in points))
        run["gone"] = sorted(set(gone_at_tail) | set(gone_file) | set(gone_in_window))
        if run["gone"]:
            reason("gone", "a node, the launcher or the recorder was gone before the end of the run or at the tail snapshot: " + ", ".join(run["gone"]))
        run["pss_missing"] = [n for n in by_role.get("node", []) if any(reading(p, n, "pss_kb") is None for p in points if proc(p, n))]
        if run["pss_missing"]:
            run["flags"].append("PSS not readable for " + ", ".join(sorted(run["pss_missing"])) + " in some samples (n/a, not 0)")

    lines = dropped_input_lines(run_dir, layout)
    run["dropped_input_lines"] = lines
    if lines and layout == "hypha":
        reason("dropped_input", f"a node reports a lost or dropped input: {lines[0]}")
    elif lines:  # ROS 2: the words are broad and a drop is not derivable there: shown, not a verdict
        run["flags"].append(f"the launch log has {len(lines)} WARN/ERROR line(s) that mention lost, dropped or overflow (not a verdict): {lines[0][:100]}")
    run["pool_warnings"] = shm_pool_warnings(run_dir) if layout == "hypha" else []
    run["player_sent"] = parse_player_counts(run_dir) if layout == "hypha" else None

    outputs = None
    run["counts"] = None
    run["tracks_per_frame_median"] = None
    try:
        outputs = bags.read_outputs(run_dir, layout)
        run["counts"] = {"tracking": len(outputs["tracking"]), "kinematic": len(outputs["kinematic"])}
        run["tracks_per_frame_median"] = median_of([n for _, n in outputs["tracking"]])
        if layout == "hypha":
            state_findings(run, outputs.get("states") or {}, [n for n, r in roles.items() if r == "node"], reason)
        for key, topic in (("tracking", bags.TRACKING), ("kinematic", bags.KINEMATIC)):
            if run["counts"][key] == 0:
                reason("empty_output", f"{topic} has 0 messages")
    except bags.BagError as error:
        reason("outputs", f"the outputs cannot be read: {error}")
    return run, outputs


# --------------------------------------------------------------------------------------------------------------------------------------------
# a series

def discover_runs(series: Path):
    """-> [(layout, dir name, round, attempt, runs.tsv row or None)]"""
    rows = read_runs_tsv(series / "runs.tsv")
    found = []
    if rows:
        for row in rows:
            found.append((row["layout"], row["dir"], int(row["round"]), int(row["attempt"]), row))
        return found
    for path in sorted(series.iterdir()) if series.is_dir() else []:
        match = re.fullmatch(r"(hypha|composable|multiprocess)-(\d+)(-retry)?", path.name)
        if match and path.is_dir():
            found.append((match.group(1), path.name, int(match.group(2)), 2 if match.group(3) else 1, None))
    return found


def apply_count_validity(runs):
    """An output count that differs by more than 1 % from the reference makes a run invalid (reason `count`). The reference of an output topic is the median over
    ALL runs of ALL layouts that are not invalid for another reason, so a layout that is consistently off invalidates only its own runs."""
    reference_pool = [r for r in runs if r["counts"] and not r["reasons"]]
    for run in runs:
        if not run["counts"]:
            continue
        for key, topic in (("tracking", bags.TRACKING), ("kinematic", bags.KINEMATIC)):
            if run["counts"][key] == 0:
                continue  # already invalid as empty
            pool = [r["counts"][key] for r in reference_pool]
            if not pool:
                run.setdefault("notes", []).append(f"{key} count not compared: no run to compare with")
                continue
            ref = statistics.median(pool)
            if ref == 0 or abs(run["counts"][key] - ref) / ref > COUNT_TOLERANCE:
                run["reasons"].append({"code": "count", "text": f"{topic}: {run['counts'][key]} messages against {ref:g} (the median over all valid runs "
                                                              f"of all layouts), more than {COUNT_TOLERANCE:.0%} apart"})


def select_runs(runs):
    """-> (used runs, basis text) of one layout: the valid ones; only the valid and not flagged where there are 3 or more of them."""
    valid = [r for r in runs if not r["reasons"]]
    clean = [r for r in valid if not r["flagged"]]
    if len(clean) >= MIN_CLEAN_RUNS:
        return clean, f"{len(clean)} valid run(s), none flagged"
    if valid:
        flagged = len(valid) - len(clean)
        if not flagged:
            return valid, f"{len(valid)} valid run(s)"
        return valid, (f"{len(valid)} valid run(s), {flagged} of them flagged (host loaded); fewer than {MIN_CLEAN_RUNS} are valid and not flagged, "
                       "so the flagged ones are in the medians")
    return [], "no valid run"


def flatten(tree, prefix=""):
    out = {}
    for key, value in (tree or {}).items():
        path = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            out.update(flatten(value, path))
        else:
            out[path] = value
    return out


def unflatten(flat):
    out = {}
    for path, value in flat.items():
        node = out
        parts = path.split(".")
        for part in parts[:-1]:
            node = node.setdefault(part, {})
        node[parts[-1]] = value
    return out


def reduce_runs(used):
    """median, min and max over the used runs of every figure. A run that has no value for a figure (null: not readable) does not count for it, and a figure
    that no run has stays in the tree as null: `n/a`, never 0."""
    columns = {}
    for run in used:
        flat = flatten(run.get("metrics"))
        for key, value in (run.get("counts") or {}).items():
            flat[f"counts.{key}"] = value
        flat["tracks_per_frame_median"] = run.get("tracks_per_frame_median")
        for path, value in flat.items():
            column = columns.setdefault(path, [])
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                column.append(value)
    def pick(fn):
        return unflatten({p: (fn(v) if v else None) for p, v in columns.items()})
    return pick(statistics.median), pick(min), pick(max), {p: len(v) for p, v in columns.items()}


# --------------------------------------------------------------------------------------------------------------------------------------------
# equal work

def interpolated_distances(reference, other):
    """Horizontal distance (m) between `other`'s positions and `reference`'s, the reference interpolated linearly at the stamps of `other`.
    Both are [(stamp_ns, x, y)] in time order. A stamp outside the reference, or inside a gap of more than 0.2 s, is not compared."""
    ref = sorted(reference)
    stamps = [s for s, _, _ in ref]
    out = []
    for stamp, x, y in other:
        i = bisect.bisect_left(stamps, stamp)
        if i < len(ref) and stamps[i] == stamp:
            rx, ry = ref[i][1], ref[i][2]
        elif i == 0 or i >= len(ref):
            continue  # outside the reference
        else:
            s0, x0, y0 = ref[i - 1]
            s1, x1, y1 = ref[i]
            if s1 - s0 > MAX_INTERPOLATION_GAP_S * 1e9:
                continue
            f = (stamp - s0) / (s1 - s0)
            rx, ry = x0 + f * (x1 - x0), y0 + f * (y1 - y0)
        out.append(math.hypot(x - rx, y - ry))
    return out


def ekf_difference(reference, other):
    """-> {median_m, p95_m, max_m, compared, of} of `other` against `reference` ([(stamp, x, y)])"""
    distances = interpolated_distances(reference, other)
    if not distances:
        return {"median_m": None, "p95_m": None, "max_m": None, "compared": 0, "of": len(other)}
    ordered = sorted(distances)
    return {"median_m": statistics.median(ordered), "p95_m": ordered[min(len(ordered) - 1, int(0.95 * len(ordered)))], "max_m": ordered[-1],
            "compared": len(ordered), "of": len(other)}


def aggregate_differences(rows):
    rows = [r for r in rows if r["median_m"] is not None]
    if not rows:
        return {"median_m": None, "p95_m": None, "max_m": None, "compared": 0, "runs": 0}
    return {"median_m": median_of([r["median_m"] for r in rows]), "p95_m": median_of([r["p95_m"] for r in rows]), "max_m": max(r["max_m"] for r in rows),
            "compared": min(r["compared"] for r in rows), "runs": len(rows)}


def equal_work(used, outputs, meta_env):
    """The counts per output topic, the EKF position difference to Hypha per ROS 2 layout, the tracks per frame."""
    result = {"counts": {}, "tracks_per_frame_median": {}, "ekf_vs_hypha": {}, "ekf_run_to_run": {}, "reference_run": None, "inputs": None, "drop_checks": None}
    for layout in LAYOUTS:
        runs = used.get(layout, [])
        result["counts"][layout] = {key: {"median": median_of([r["counts"][key] for r in runs if r.get("counts")]),
                                          "min": min((r["counts"][key] for r in runs if r.get("counts")), default=None),
                                          "max": max((r["counts"][key] for r in runs if r.get("counts")), default=None)} for key in ("tracking", "kinematic")}
        result["tracks_per_frame_median"][layout] = median_of([r["tracks_per_frame_median"] for r in runs])
    hypha = used.get("hypha", [])
    if hypha:
        ref = hypha[0]
        result["reference_run"] = ref["dir"]
        ref_track = outputs[ref["dir"]]["kinematic"]
        for layout in ROS2:
            rows = []
            for run in used.get(layout, []):
                diff = ekf_difference(ref_track, outputs[run["dir"]]["kinematic"])
                diff["dir"] = run["dir"]
                rows.append(diff)
            result["ekf_vs_hypha"][layout] = {"runs": rows, **aggregate_differences(rows)}
    for layout in LAYOUTS:
        runs = used.get(layout, [])
        if len(runs) >= 2:
            ref_track = outputs[runs[0]["dir"]]["kinematic"]
            rows = [dict(ekf_difference(ref_track, outputs[r["dir"]]["kinematic"]), dir=r["dir"]) for r in runs[1:]]
            result["ekf_run_to_run"][layout] = {"against": runs[0]["dir"], "runs": rows, **aggregate_differences(rows)}
    result["inputs"] = input_counts(used, meta_env)
    result["drop_checks"] = {
        "hypha": "node logs scanned for a lost or dropped input (WARN/ERROR lines), and the `dropped` counters of every node's ~/state (the last message of each in the "
                 "run's recording, about a second before the player's end: the clock stops with it): an input with a dropped sample makes the run invalid. A node with no ~/state in the "
                 "recording is named in the run's flags and its counters are unread",
        "ros2": "not derivable: `ros2 bag play` prints no count of what it sent and no subscriber of the stack keeps a count; the launch log is scanned like Hypha's "
                "logs. A node that dropped inputs would show as an output count more than 1 % under the other layouts'",
    }
    return result


def input_counts(used, meta_env):
    """Messages the player had for the five inputs: what `hypha play` printed (per run), and what the rewritten bag of ROS 2 holds (sqlite3 count)."""
    hypha = [r["player_sent"] for r in used.get("hypha", []) if r.get("player_sent")]
    bag_counts = None
    path = (meta_env or {}).get("bag_ros2_xyzirc")
    if path and Path(path).is_dir():
        import sqlite3
        files = sorted(Path(path).glob("*.db3"))
        if files:
            try:
                connection = sqlite3.connect(f"file:{files[0]}?mode=ro", uri=True)
                try:
                    bag_counts = {name: n for name, n in connection.execute(
                        "select t.name, count(*) from messages m join topics t on t.id = m.topic_id group by t.name")}
                finally:
                    connection.close()
            except sqlite3.Error:
                bag_counts = None
    if not hypha and not bag_counts:
        return None
    topics = sorted(set().union(*[set(h) for h in hypha]) if hypha else set())
    played = {t: median_of([h.get(t) for h in hypha]) for t in topics}
    bag = None if bag_counts is None else {t: bag_counts.get(t) for t in topics}
    return {"hypha_played": played, "ros2_bag_holds": bag, "equal": None if not played or bag is None else all(played[t] == bag[t] for t in topics)}


# --------------------------------------------------------------------------------------------------------------------------------------------
# the whole series

NOISE_THRESHOLD_PCT = 25


def noise_control(layouts):
    """The processes that are the same in both ROS 2 layouts (the localization nodes: the perception nodes are one process in the composable layout and
    twelve less six in the other) must cost the same in both: their summed CPU in the two layouts' medians is a control on the noise of the measurement."""
    a, b = (get(layouts[l]["median"], "nodes") or {} for l in ROS2)
    shared = sorted(set(a) & set(b))
    if not shared:
        return None
    sums = []
    for nodes in (a, b):
        values = [(nodes[n] or {}).get("cpu_s") for n in shared]
        sums.append(None if any(v is None for v in values) else sum(values))
    stack = [get(layouts[l]["median"], "stack.cpu_s") for l in ROS2]

    def difference(x, y):
        return None if x is None or y is None or min(x, y) <= 0 else abs(x - y) / min(x, y) * 100
    diff = difference(*sums)
    return {"nodes": shared, "composable_cpu_s": sums[0], "multiprocess_cpu_s": sums[1], "difference_pct": diff, "threshold_pct": NOISE_THRESHOLD_PCT,
            "warning": diff is not None and diff > NOISE_THRESHOLD_PCT, "stack_difference_pct": difference(*stack)}


def steal_summary(layouts):
    """The steal of the VM over the window of every run that has the reading: {runs_read, max_s, max_run}"""
    values = [(d, v) for d, v in all_container_values(layouts, "steal_s") if v is not None]
    if not values:
        return {"runs_read": 0, "max_s": None, "max_run": None}
    run, value = max(values, key=lambda x: x[1])
    return {"runs_read": len(values), "max_s": value, "max_run": run}


def analyse(series: Path, params_table: str | None = None):
    series = Path(series)
    meta_env = read_env(series / "meta.env") or {}
    runs, outputs = [], {}
    previous = None
    for layout, name, round_no, attempt, row in discover_runs(series):
        run, out = load_run(series, layout, name, round_no, attempt, row)
        # runs.tsv is in the order of execution: a retry's predecessor is the attempt that failed
        run["predecessor"] = previous
        previous = (layout, name)
        runs.append(run)
        if out is not None:
            outputs[name] = out
    apply_count_validity(runs)
    layouts, used = {}, {}
    for layout in LAYOUTS:
        mine = [r for r in runs if r["layout"] == layout]
        chosen, basis = select_runs(mine)
        used[layout] = chosen
        median, low, high, n_values = reduce_runs(chosen)
        layouts[layout] = {"label": LABEL[layout], "runs": mine, "n_runs": len(mine), "n_valid": sum(1 for r in mine if not r["reasons"]),
                           "n_flagged": sum(1 for r in mine if r["flagged"]), "n_used": len(chosen), "used": [r["dir"] for r in chosen], "basis": basis,
                           "median": median, "min": low, "max": high, "n_values": n_values,
                           "base": None if not chosen else ("including_flagged" if any(r["flagged"] for r in chosen) else "clean")}
    invalid = [{"layout": r["layout"], "dir": r["dir"], "reasons": r["reasons"]} for r in runs if r["reasons"]]
    eq = equal_work(used, outputs, meta_env)
    flagged = [r["dir"] for r in runs if r["flagged"]]
    meta = {"series": series.name, "env": meta_env, "runs_total": len(runs), "runs_invalid": len(invalid), "runs_flagged": len(flagged),
            "flagged": flagged, "window": "start snapshot to tail snapshot", "clk_tck": CLK_TCK, "min_clean_runs": MIN_CLEAN_RUNS,
            "count_tolerance": COUNT_TOLERANCE, "params_table": params_table, "noise_control": noise_control(layouts), "steal": steal_summary(layouts),
            "hold_fast_cores": meta_env.get("hold_fast_cores"), "hold_cpus": meta_env.get("hold_cpus")}
    for r in runs:
        r["status"] = "invalid" if r["reasons"] else ("flagged" if r["flagged"] else "valid")
    return {"layouts": layouts, "equal_work": eq, "invalid": invalid, "meta": meta}


# --------------------------------------------------------------------------------------------------------------------------------------------
# Markdown

def fmt(value, digits=1):
    if value is None:
        return "n/a"
    if isinstance(value, float) and not math.isfinite(value):
        return "n/a"
    return f"{value:,.{digits}f}"


def get(tree, path):
    node = tree
    for part in path.split("."):
        if not isinstance(node, dict) or part not in node:
            return None
        node = node[part]
    return node


def cell(results, layout, path, digits):
    entry = results["layouts"][layout]
    med = get(entry["median"], path)
    if med is None:
        return "n/a"
    low, high = get(entry["min"], path), get(entry["max"], path)
    n = entry["n_values"].get(path, 0)
    text = fmt(med, digits)
    if n > 1:
        text += f" ({fmt(low, digits)}–{fmt(high, digits)})"
    return text


def ratio(results, layout, path):
    a, b = get(results["layouts"][layout]["median"], path), get(results["layouts"]["hypha"]["median"], path)
    if a is None or b is None or b == 0:
        return None
    return a / b


def headline_table(results, other):
    lines = [f"| metric | {LABEL['hypha']} | {LABEL[other]} | ratio {LABEL[other]} / hypha | |", "|---|---|---|---|---|"]
    worse = []
    for label, path, digits in HEADLINE:
        r = ratio(results, other, path)
        if r is None:
            note, rtext = "", "n/a"
        else:
            rtext = f"{r:.2f}"
            if round(r, 2) < 1:
                note = "**Hypha is higher**"
                if not label.startswith("context"):
                    worse.append(label)
            elif round(r, 2) == 1:
                note = "equal"
            else:
                note = "ROS 2 is higher"
        lines.append(f"| {label} | {cell(results, 'hypha', path, digits)} | {cell(results, other, path, digits)} | {rtext} | {note} |")
    return lines, worse


def scope_table(results, scope, rows, title):
    lines = [f"### {title}", "", "| figure | " + " | ".join(f"{LABEL[l]} (n={results['layouts'][l]['n_used']})" for l in LAYOUTS) + " |", "|---|---|---|---|"]
    for label, key, digits in rows:
        lines.append(f"| {label} | " + " | ".join(cell(results, l, f"{scope}.{key}", digits) for l in LAYOUTS) + " |")
    return lines + [""]


def predecessor_text(run):
    """the run before this one in the order of execution (for a retry, the attempt that failed)"""
    before = run.get("predecessor")
    return "none" if before is None else before[1]


def run_row(run):
    host = run["host"]
    load = "n/a" if host["load1_before"] is None else f"{host['load1_before']:.2f}" + ("" if host["load1_after"] is None else f" → {host['load1_after']:.2f}")
    if run["reasons"]:
        status = "INVALID: " + ", ".join(sorted({r["code"] for r in run["reasons"]}))
    elif run["flagged"]:
        status = "valid, FLAGGED (host loaded)"
    else:
        status = "valid"
    m = run.get("metrics") or {}
    stack, container = m.get("stack") or {}, m.get("container") or {}
    counts = run.get("counts") or {}
    vm = " / ".join(fmt(host.get(k), 2) for k in ("vm_load1", "vm_load5", "vm_load15"))
    return (f"| {LABEL[run['layout']]} | {run['dir']} | {fmt(run.get('position'), 0)} | {predecessor_text(run)} | {status} | {load} | {fmt(host.get('load5_before'), 2)} / {fmt(host.get('load15_before'), 2)} | {host['gate'] or 'n/a'} | {vm} | {host.get('vm_gate') or 'n/a'} | {fmt(run['exit_code'], 0)} | "
            f"{fmt(run.get('window_s'), 1)} | {fmt(counts.get('tracking'), 0)} | {fmt(counts.get('kinematic'), 0)} | {fmt(stack.get('cpu_s'), 1)} | "
            f"{fmt(stack.get('pss_mean_mib'), 1)} | {fmt(container.get('anon_shmem_tail_mib'), 1)} | {'; '.join(run['flags']) or ''} |")


def beyond_sections(table_text: str):
    """The 'ROS 2 does beyond the port' lists of params.py --table: [(node, [items])]"""
    out = []
    node = None
    items = None
    for line in table_text.splitlines():
        if line.startswith("## "):
            node, items = line[3:].strip(), None
        elif line.startswith("ROS 2 does beyond the port"):
            items = []
            out.append((node, items))
        elif items is not None and line.startswith("- "):
            items.append(line[2:])
        elif items is not None and line.startswith("#"):
            items = None
    return out


def bag_sizes_text(env):
    h, r = num(env.get("bag_hypha_bytes")), num(env.get("bag_ros2_xyzirc_bytes"))
    if h and r:
        return f"a {h / 1e6:.0f} MB mcap on the Hypha side and a {r / 1e6:.0f} MB db3 on the ROS 2 side"
    return "a different bag on each side"


def single_thread_text(layouts):
    nodes = get(layouts["hypha"]["median"], "nodes") or {}
    maxima = [(m or {}).get("threads_max") for m in nodes.values()]
    if not maxima or any(v is None for v in maxima):
        return ""
    if all(v <= 1 for v in maxima):
        return "Hypha's nodes had one thread each in every sample, so their counts lose nothing."
    return "Hypha's nodes had more than one thread in some sample (see the thread columns): their counts may be lower bounds too."


def node_count_text(layouts):
    n = len(get(layouts["hypha"]["median"], "nodes") or {})
    return str(n) if n else "listed"


def pool_text(layouts):
    seen = {}
    for r in layouts["hypha"]["runs"]:
        for topic, size, shm in r.get("pool_warnings") or []:
            seen[topic] = (size, shm)
    if not seen:
        return ""
    topic, (size, shm) = max(seen.items(), key=lambda kv: kv[1][0])
    return (f"- Hypha's nodes warn that the publisher pool of `{topic}` reserves {size / 1e9:.1f} GB of the {shm / 2**30:.0f} GiB of /dev/shm"
            + (f" (and of {len(seen) - 1} other topic(s))" if len(seen) > 1 else "") + "; a reservation, not touched memory: the shmem figures above are what was touched.")


def tail_text(results):
    runs = [r for l in LAYOUTS for r in results["layouts"][l]["runs"]]
    tails = sorted({r["events"].get("tail_s") for r in runs if r.get("events") and r["events"].get("tail_s")} or {(results["meta"]["env"] or {}).get("tail_s") or "n/a"})
    return "/".join(tails)


def perf_text(results):
    runs = [r for l in LAYOUTS for r in results["layouts"][l]["runs"] if r.get("events")]
    seen = {r["events"].get("perf_available") for r in runs} - {None}
    if not seen:
        return "not used; whether it was available in the containers is not recorded for this series."
    if seen == {"0"}:
        return "not used (`perf` is not installed in the containers; CPU time is read from /proc, no hardware counters)."
    return "not used (CPU time is read from /proc, no hardware counters)" + (f"; `perf` is present in the containers of some run(s)." if "1" in seen else ".")


def basis_description(entry):
    if not entry["n_used"]:
        return "no valid run"
    return f"{entry['n_used']} run(s), " + ("none flagged" if entry["base"] == "clean" else f"{sum(1 for r in entry['runs'] if r['dir'] in entry['used'] and r['flagged'])} of them flagged (host loaded)")


def basis_lines(results, other):
    """the runs under the two columns of a headline table; a marker when one side is medians of clean runs and the other includes flagged ones"""
    a, b = results["layouts"]["hypha"], results["layouts"][other]
    lines = [f"Medians over: hypha {basis_description(a)}; {LABEL[other]} {basis_description(b)}."]
    if a["base"] != b["base"] and a["base"] and b["base"]:
        lines.append(f"**The two columns are not on the same basis:** one is medians of runs that were not flagged, the other includes runs flagged as run on a loaded host.")
    return lines


def noise_lines(noise):
    if not noise or noise["difference_pct"] is None:
        return []
    text = (f"Noise control: the {len(noise['nodes'])} localization nodes ({', '.join(noise['nodes'])}) are the same processes in both ROS 2 layouts. "
            f"Their summed CPU is {fmt(noise['composable_cpu_s'], 1)} s in ros2-composable and {fmt(noise['multiprocess_cpu_s'], 1)} s in ros2-multiprocess, "
            f"{noise['difference_pct']:.0f} % apart (of the lower).")
    lines = [text]
    if noise["warning"]:
        stack = noise["stack_difference_pct"]
        diff = noise["difference_pct"]
        if stack is not None and stack < diff:
            lines.append(f"**WARNING: that is more than {noise['threshold_pct']} % and larger than the difference between the two layouts in the stack total "
                         f"({stack:.0f} %): if it is host noise, the noise exceeds the layout difference.** Read the comparison of the two ROS 2 layouts with that noise in mind "
                         "(more runs, a quieter host).")
        elif stack is None:
            lines.append(f"That is more than {noise['threshold_pct']} %, and the difference between the two layouts in the stack total is not known: the two cannot be compared.")
        else:
            relation = "as large as" if stack == diff else "larger than"
            lines.append(f"That is more than {noise['threshold_pct']} %, but the difference between the two layouts in the stack total ({stack:.0f} %) is {relation} it: "
                         "the noise and the layout difference are comparable, not shown to be one and the other.")
        lines.append("The difference of the shared nodes may be noise or an effect of the layout itself on those nodes (thread contention in the one container, more DDS "
                     "participants in the other), and this control cannot tell which.")
    return lines


def toolchain_lines(env):
    """The compiler and library versions of the two images (meta.env `toolchain_<side>_<what>`), and what they imply."""
    sides = {side: {k[len(f"toolchain_{side}_"):]: v for k, v in env.items() if k.startswith(f"toolchain_{side}_")} for side in ("hypha", "ros2")}
    if not sides["hypha"] and not sides["ros2"]:
        return ["- Toolchains: not recorded for this series (meta.env has no `toolchain_*`)."]
    names = ("gcc", "os", "libc6", "libstdc++6", "libpcl-dev", "libeigen3-dev", "ros-humble-rclcpp", "ros-humble-cyclonedds")
    lines = []
    for side, label in (("hypha", "Hypha builder image (the nodes are built and run in it)"), ("ros2", "ROS 2 image")):
        items = sides[side]
        lines.append(f"- {label}: " + ("n/a" if not items else "; ".join((items[n] if n == "gcc" else f"{n} {items[n]}") for n in names if n in items and items[n] != "not installed")) + ".")
    keys = [n for n in names if n in sides["hypha"] and n in sides["ros2"] and "not installed" not in (sides["hypha"][n], sides["ros2"][n])]
    different = [n for n in keys if sides["hypha"][n] != sides["ros2"][n]]
    if different:
        lines.append("- **The two sides are not built with the same compiler and libraries** (" + ", ".join(different) + "): a newer compiler, libc or PCL/Eigen changes the cost of "
                     "a node by itself. Per node that cuts both ways (a newer toolchain is not slower by rule), so no per-node figure here is a statement about the framework alone.")
    elif keys:
        lines.append("- The compiler and the libraries compared above are the same on both sides.")
    return lines


def runtime_name(env):
    """the container runtime as meta.env names it (`OrbStack (docker 29.8.2, runtime runc)` -> `OrbStack`); n/a without it"""
    text = (env.get("container_runtime") or "").strip()
    return text.split(" (")[0] if text else "n/a"


def order_lines(layouts):
    """The layout order of each round (first attempts), what the order balances, and the predecessors that actually occurred (execution order, retries included)."""
    rounds = {}
    for layout in LAYOUTS:
        for r in layouts[layout]["runs"]:
            if r["attempt"] == 1 and r.get("position") is not None:
                rounds.setdefault(r["round"], []).append((r["position"], layout))
    if not rounds:
        return ["Layout order: not recorded for this series (no position in runs.tsv)."]
    orders = {n: [l for _, l in sorted(items)] for n, items in sorted(rounds.items())}
    text = "; ".join(f"round {n}: " + ", ".join(LABEL[l] for l in order) for n, order in orders.items())
    positions = {}
    for order in orders.values():
        for i, layout in enumerate(order):
            positions[(layout, i + 1)] = positions.get((layout, i + 1), 0) + 1
    complete = all(len(o) == len(LAYOUTS) for o in orders.values())
    multiple = complete and len(orders) % 6 == 0
    # a multiple of 6 rounds balances only if each of the six permutations ran equally often (equal positions alone also come from other mixes of orders)
    permutations = {}
    for order in orders.values():
        permutations[tuple(order)] = permutations.get(tuple(order), 0) + 1
    all_permutations = set(permutations) == set(itertools.permutations(LAYOUTS)) and len(set(permutations.values())) == 1
    balanced = multiple and all_permutations and len(set(positions.get((l, i), 0) for l in LAYOUTS for i in (1, 2, 3))) == 1
    if multiple and not balanced:
        design = (f"The series has {len(orders)} complete rounds, a multiple of 6, but its orders are not each of the six permutations of the three layouts equally often, "
                  "so the positions and predecessors are not balanced by design here: a layout's figures may carry the effect of the position it stood in or of the run before it.")
    elif balanced:
        each = len(orders) // 3
        design = (f"The rounds ran the six permutations of the three layouts {len(orders) // 6} time(s) each, so every layout stood in every position {each} time(s) and, within a round, "
                  f"followed each of the two others {each} time(s). The first run of a round follows the last run of the round before it, which the design does not balance "
                  "(it can be the same layout).")
    else:
        design = (f"The series has {len(orders)} round(s); the design (the six permutations in turn) balances positions and predecessors only over a multiple of 6 complete rounds, "
                  "so here it does not: a layout's figures may carry the effect of the position it stood in or of the run before it.")
    pred = {}
    for layout in LAYOUTS:
        for r in layouts[layout]["runs"]:
            before = r.get("predecessor")
            key = "start of the series" if before is None else ("retry of the same run" if before[1] == r["dir"].replace("-retry", "") and r["attempt"] > 1 else LABEL[before[0]])
            pred.setdefault(layout, {})[key] = pred.setdefault(layout, {}).get(key, 0) + 1
    pred_text = "; ".join(f"{LABEL[l]} ran after " + ", ".join(f"{k} {v}x" for k, v in sorted(pred[l].items())) for l in LAYOUTS if l in pred)
    return [f"Layout order (position column of the table of runs): {text}.", design,
            f"Predecessors as they happened (execution order, retries included; a retry's predecessor is the attempt that failed): {pred_text}."]


def all_container_values(layouts, key):
    """[(run dir, value)] of container.<key> over every run that has metrics, whether it is used or not"""
    return [(r["dir"], r["metrics"]["container"].get(key)) for l in LAYOUTS for r in layouts[l]["runs"] if r.get("metrics")]


def kernel_memory_lines(results):
    layouts = results["layouts"]
    charged = [v for _, v in all_container_values(layouts, "kernel_charged_tail_mib") if v is not None]
    socks = [v for _, v in all_container_values(layouts, "sock_mem_peak_mib") if v is not None]
    lines = []
    if not charged:
        lines.append("Kernel memory: `memory.stat` of the cgroup has no `sock`, `kernel` or `slab` key in any run, so whether the cgroup is charged for kernel memory is unknown.")
    elif max(charged) == 0:
        lines.append(f"Kernel memory: this VM charges no kernel memory to the cgroup (`sock`, `kernel` and `slab` of `memory.stat` are 0 at the tail in all {len(charged)} run(s) read). "
                     "The kernel socket buffers of ROS 2's DDS (UDP) and the kernel stacks of its threads are therefore in neither anon + shmem nor `memory.current`, and not in PSS "
                     "(which counts user pages): without the rows below they are invisible, and ROS 2 would look cheaper than it is.")
    else:
        lines.append(f"Kernel memory: the cgroup is charged for kernel memory here (`sock` + `kernel` + `slab` at the tail: largest {max(charged):.1f} MiB over {len(charged)} run(s)); "
                     "that part is in `memory.current` but not in anon + shmem or PSS.")
    if socks:
        lines.append("Kernel socket buffers are read from `/proc/net/sockstat`. Its TCP and UDP `mem` counters are the kernel's protocol-wide ones: the whole VM is in them, so a "
                     "container that is busy on the network at the same time is in the figure (measured: a buffer filled in one container shows in the `mem` of another). The baseline "
                     "is the counter as a fresh container reads it just before the run's container starts, and the figure is the counter at each sample of the window minus that "
                     f"baseline (peak and mean; nothing is clamped, a negative value is another container giving memory back; largest peak over the {len(socks)} run(s) read: "
                     f"{max(socks):.1f} MiB). Sampling is once a second and can miss a short peak of socket-buffer memory. The socket counts and the fragment memory are those of "
                     "the container's own network namespace.")
    else:
        lines.append("`/proc/net/sockstat` was not readable in any run: the kernel socket buffers are not measured.")
    return lines


def hold_line(meta):
    """One sentence on the condition the series ran under: performance cores held by busy loops on the VM's spare vCPUs, or not (meta.env `hold_fast_cores`, `hold_cpus`)."""
    held = meta.get("hold_fast_cores")
    env = meta.get("env") or {}
    if held == "1":
        return (f"Performance cores held: during every run (`hold=on` in its host_load.txt) busy loops ran on vCPU(s) {meta.get('hold_cpus') or 'n/a'} of the container VM, "
                f"outside the stack's cpuset ({env.get('container_cpuset', 'n/a')}), so that the host kept the VM's bursts on its performance cores.")
    if held == "0":
        return ("Performance cores not held: no busy loop ran on the VM's spare vCPUs, so on an Apple-silicon host a quiet VM's short bursts may run on efficiency cores, "
                "which adds CPU seconds, more to the lighter stack.")
    return "Performance cores held or not: not recorded for this series (meta.env has no `hold_fast_cores`)."


def steal_lines(meta):
    steal = meta.get("steal") or {}
    if not steal.get("runs_read"):
        return ["CPU steal (`/proc/stat`) was not readable in any run: stolen time is not visible here."]
    if steal["max_s"] == 0:
        return [f"CPU steal (`/proc/stat`, the VM's) is 0 in all {steal['runs_read']} run(s) read. A hypervisor that does not report steal also shows 0: this figure "
                "does not show that the host did not take CPU time from the VM, so host contention is not visible through it; the load gates and the host load of each run are the only "
                "controls."]
    return [f"CPU steal (`/proc/stat`, the VM's) over the window: largest {steal['max_s']:.2f} s ({steal['max_run']}), {steal['runs_read']} run(s) read: "
            "time the hypervisor took from the VM, i.e. host contention that the load gates did not stop."]


def startup_table(results):
    layouts = results["layouts"]
    lines = ["## Startup (before the window)", "",
             "From the launch to ready (every node in the graph, both outputs advertised and recorded), measured at the `ready` snapshot; the window starts after the settle. "
             "ROS 2 loads the nodes of a container and discovers them over DDS; Hypha's nodes find each other through shared memory. "
             "The memory figures are those at the moment of ready, the CPU is what the processes had used since they started.", "",
             "| figure | " + " | ".join(f"{LABEL[l]} (n={layouts[l]['n_used']})" for l in LAYOUTS) + " |", "|---|---|---|---|"]
    for label, key, digits in STARTUP_ROWS:
        lines.append(f"| {label} | " + " | ".join(cell(results, l, f"startup.{key}", digits) for l in LAYOUTS) + " |")
    return lines + [""]


def render(results) -> str:
    meta, env = results["meta"], results["meta"]["env"]
    layouts = results["layouts"]
    out = []
    w = out.append
    w("# Autoware stack on Hypha and on ROS 2: resource comparison")
    w("")
    w(f"Series `{meta['series']}`: {meta['runs_total']} runs, {meta['runs_invalid']} invalid (listed below, left out of the medians), "
      f"**{meta['runs_flagged']} flagged as run on a loaded host** ({', '.join(meta['flagged']) or 'none'}).")
    for layout in LAYOUTS:
        e = layouts[layout]
        w(f"- {LABEL[layout]}: {e['n_runs']} run(s), {e['n_valid']} valid, {e['n_flagged']} flagged; medians over {e['n_used']}: {e['basis']}.")
    w("")
    w(hold_line(meta))
    if meta["runs_flagged"]:
        w("")
        w("A flagged run waited for the host load to fall under the limit and ran anyway (`gate=timeout`: another process kept the host busy), or waited for the VM's own load "
          "(the run before it leaves it high) and ran anyway (`vm_gate=timeout`, or `unknown` where the VM's load could not be read). "
          "Medians include flagged runs only where fewer than three valid, unflagged runs exist for a layout (see the basis above); "
          "every number from such a series is a statement about this machine under that load.")
    for line in noise_lines(meta.get("noise_control")):
        w("")
        w(line)
    w("")
    for line in order_lines(layouts):
        w(line)
        w("")
    w("Ratios are ros2 / hypha, so a ratio above 1 means ROS 2 uses more. Cells are the median over the used runs (min–max where there is more than one). "
      "The stack is the sum over the processes of role `node` between the start snapshot and the tail snapshot; the launcher, the player and the recorder "
      "are never in it.")
    w("")
    for other in ROS2:
        lines, worse = headline_table(results, other)
        w(f"## Headline: hypha against {LABEL[other]}")
        w("")
        out.extend(lines)
        w("")
        for line in basis_lines(results, other):
            w(line)
        w("")
        if worse:
            w(f"Hypha is higher than {LABEL[other]} on: " + "; ".join(worse) + ".")
        else:
            w(f"No headline metric is higher on Hypha than on {LABEL[other]}.")
        w("")
    w("Memory: the headline is the PSS sum of the nodes (mean over the window and peak); the container's anon + shmem is context, because it also holds the launcher "
      "and the recorder, whose implementations differ by side. PSS divides a shared page among the processes that map it, so Hypha's iceoryx2 shared memory is in the "
      "PSS of the nodes **and** of `hypha play` and `hypha record`, which map it too: the share that falls on the player and the recorder is not in the stack sum "
      "(the row \"of which PSS of shared memory\" shows what the nodes hold). "
      "The file cache and `memory.peak` of the cgroup are context only: the player reads " + bag_sizes_text(env) + ", and the VM reclaims cache on its own.")
    w("")
    for line in kernel_memory_lines(results):
        w(line)
        w("")
    w("## Figures per layout")
    w("")
    out.extend(scope_table(results, "stack", SCOPE_ROWS, "Stack only (processes of role node)"))
    out.extend(scope_table(results, "player", SCOPE_ROWS, "Player only (`hypha play` / `ros2 bag play`)"))
    w("The player is gone when the `end` snapshot is taken, so its figures are those of its last sample (up to one second before it exits).")
    w("")
    out.extend(scope_table(results, "recorder", SCOPE_ROWS, "Recorder (`hypha record` / `ros2 bag record`), apart"))
    out.extend(scope_table(results, "launcher", SCOPE_ROWS, "Launcher (`ros2 launch`), apart"))
    out.extend(scope_table(results, "everything", SCOPE_ROWS, "Everything: nodes, launcher, helper, player and recorder (the sampler is left out)"))
    out.extend(scope_table(results, "container", CONTAINER_ROWS, "Container (cgroup totals, include the launcher, the recorder, the player and the sampler)"))
    w(f"`/proc/stat` ctxt, steal and the load average are those of the whole container VM ({runtime_name(env)}), not of the cgroup: every other container that runs in the VM is in them.")
    w("")
    for line in steal_lines(meta):
        w(line)
        w("")
    out.extend(startup_table(results))
    w("## Figures per node")
    w("")
    w("Median over the used runs. In the composable layout the six perception nodes are threads of one process, `perception_container`, and cannot be told apart.")
    w("")
    for layout in LAYOUTS:
        e = layouts[layout]
        names = sorted(get(e["median"], "nodes") or {})
        w(f"### {LABEL[layout]} (n={e['n_used']})")
        w("")
        w("| node | hosts | " + " | ".join(c[0] for c in NODE_COLUMNS) + " |")
        w("|---|---|" + "---|" * len(NODE_COLUMNS))
        hosted = {}
        for r in e["runs"]:
            hosted.update(r.get("hosted") or {})
        for name in names:
            w(f"| {name} | {', '.join(hosted.get(name, [])) or ''} | " + " | ".join(cell(results, layout, f"nodes.{name}.{key}", d) for _, key, d in NODE_COLUMNS) + " |")
        w("")
    w("## CPU and context switches per process and run")
    w("")
    w("Each cell is `CPU s / context switches per second` of one process in one run (window start to tail). A run marked * is not used in the medians (invalid or "
      "flagged: see the table of runs). The localization nodes are the same processes in both ROS 2 layouts, so they are a control on the noise between runs "
      "and layouts.")
    w("")
    for line in noise_lines(meta.get("noise_control")):
        w(line)
        w("")
    for layout in LAYOUTS:
        e = layouts[layout]
        runs = [r for r in e["runs"] if r.get("metrics")]
        names = sorted({n for r in runs for n in r["metrics"]["nodes"]})
        if not runs or not names:
            continue
        w(f"### {LABEL[layout]}")
        w("")
        w("| process | " + " | ".join(r["dir"] + ("" if r["dir"] in e["used"] else " *") for r in runs) + " |")
        w("|---|" + "---|" * len(runs))
        for name in names:
            cells = []
            for r in runs:
                m = r["metrics"]["nodes"].get(name)
                cells.append("n/a" if not m else f"{fmt(m.get('cpu_s'), 1)} / {fmt(m.get('ctx_per_s'), 0)}")
            w(f"| {name} | " + " | ".join(cells) + " |")
        w("")
    eq = results["equal_work"]
    w("## Equal work")
    w("")
    w("### Messages on the two output topics")
    w("")
    w("| layout | tracking objects | kinematic_state |")
    w("|---|---|---|")
    for layout in LAYOUTS:
        c = eq["counts"][layout]
        w(f"| {LABEL[layout]} | " + " | ".join(cell(results, layout, f"counts.{k}", 0) for k in ("tracking", "kinematic")) + " |")
    w("")
    w(f"A run whose count differs by more than {COUNT_TOLERANCE:.0%} from the median over all runs of all layouts that are not invalid for another reason is invalid. A count that is 0 is invalid whatever the others have.")
    w("")
    if eq["inputs"]:
        inp = eq["inputs"]
        w("### Inputs")
        w("")
        w("| input topic | `hypha play` published | the rewritten ROS 2 bag holds |")
        w("|---|---|---|")
        for topic, n in sorted(inp["hypha_played"].items()):
            bag = (inp["ros2_bag_holds"] or {}).get(topic)
            w(f"| `{topic}` | {fmt(n, 0)} | {fmt(bag, 0)} |")
        w("")
    w("### EKF position, Hypha against ROS 2")
    w("")
    if eq["reference_run"]:
        w(f"`/localization/kinematic_state` x, y of every used ROS 2 run against the first used Hypha run (`{eq['reference_run']}`): the Hypha trajectory is interpolated "
          f"linearly at the header stamps of the ROS 2 messages (a stamp outside it, or in a gap of more than 0.2 s, is not compared). Horizontal distance in metres.")
        w("")
        w("| layout | runs | compared (fewest) | median m | p95 m | max m |")
        w("|---|---|---|---|---|---|")
        for layout in ROS2:
            d = eq["ekf_vs_hypha"].get(layout, {})
            w(f"| {LABEL[layout]} against hypha | {d.get('runs', 0)} | {fmt(d.get('compared'), 0)} | {fmt(d.get('median_m'), 4)} | {fmt(d.get('p95_m'), 4)} | {fmt(d.get('max_m'), 4)} |")
        for layout in LAYOUTS:
            d = eq["ekf_run_to_run"].get(layout)
            if d:
                w(f"| {LABEL[layout]} run to run (against `{d['against']}`) | {d['runs']} | {fmt(d['compared'], 0)} | {fmt(d['median_m'], 4)} | {fmt(d['p95_m'], 4)} | {fmt(d['max_m'], 4)} |")
        w("")
        if eq["ekf_run_to_run"]:
            w("The run-to-run rows are the noise floor: how far two runs of the same layout are from each other.")
    else:
        w("n/a: no valid Hypha run.")
    w("")
    w("### Tracks per frame")
    w("")
    w("| layout | tracks per frame, median of the per-run medians |")
    w("|---|---|")
    for layout in LAYOUTS:
        w(f"| {LABEL[layout]} | {fmt(eq['tracks_per_frame_median'][layout], 1)} |")
    w("")
    w("### Dropped inputs")
    w("")
    w(f"- Hypha: {eq['drop_checks']['hypha']}.")
    w(f"- ROS 2: {eq['drop_checks']['ros2']}.")
    w("")
    w("## Every run")
    w("")
    w("| layout | run | position | ran after | status | host load 1 min (before → after) | host load 5 / 15 min before | gate | VM load 1 / 5 / 15 min at the gate | VM gate | exit | window s | tracking | kinematic | stack CPU s | PSS mean MiB | container anon+shmem MiB (context) | flags |")
    w("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for layout in LAYOUTS:
        for run in layouts[layout]["runs"]:
            w(run_row(run))
    w("")
    w("## Invalid runs")
    w("")
    if not results["invalid"]:
        w("None.")
    for item in results["invalid"]:
        w(f"- `{item['dir']}` ({LABEL[item['layout']]}): " + "; ".join(f"**{r['code']}**: {r['text']}" for r in item["reasons"]))
    w("")
    w("## Setup and caveats")
    w("")
    w("- Machine: " + f"{env.get('host_model', 'n/a')} ({env.get('host_cpu', 'n/a')}, {env.get('host_cpus', 'n/a')} CPUs, {int(num(env.get('host_memory_bytes')) or 0) // 2**30} GiB), "
      f"{env.get('host_os', 'n/a')}; containers by {env.get('container_runtime', 'n/a')} in a VM of {env.get('docker_cpus', 'n/a')} vCPUs and "
      f"{int(num(env.get('docker_memory_bytes')) or 0) // 2**30} GiB (kernel {env.get('container_vm_kernel', 'n/a')}).")
    w("- The vCPUs of the VM float over the host's cores: the cpuset (" + f"{env.get('container_cpuset', 'n/a')}; stack on {env.get('stack_cpus', 'n/a')}, player, recorder and sampler on "
      f"{env.get('player_cpus', 'n/a')}) pins the container to vCPUs, not to physical cores, and the host runs other things. Absolute times are for this machine only; "
      "the host load of every run is in the table above.")
    w(f"- Container: memory {env.get('container_memory', 'n/a')}, shm {env.get('container_shm_size', 'n/a')}, CPU quota {env.get('container_cpu_quota', 'n/a')}, "
      f"clock {env.get('clock_hz', 'n/a')} Hz, {env.get('settle_s', 'n/a')} s settle after ready, ready timeout {env.get('ready_timeout_s', 'n/a')} s; "
      f"page cache: {env.get('page_cache', 'n/a')}.")
    w(f"- Load gates: the host's 1 min load below {env.get('load_limit', 'n/a')} for at most {env.get('load_wait_s', 'n/a')} s, and the container VM's own 1 min load (what the run before "
      f"it left behind) below {env.get('vm_load_limit', 'n/a')} for at most {env.get('vm_load_wait_s', 'n/a')} s; then the run goes ahead and is flagged. The load of the VM during the window is "
      "context only (the stack adds to it); it is not a headline figure.")
    w(f"- Commits: this repository `{env.get('repo_commit', 'n/a')[:12]}` (dirty files: {env.get('repo_dirty', 'n/a')}), Hypha `{env.get('hypha_commit', 'n/a')[:12]}`; "
      f"images `{env.get('ros2_image', 'n/a')}`, `{env.get('hypha_builder_image', 'n/a')}`.")
    w(f"- Inputs: {env.get('bag_hypha_bytes', 'n/a')} bytes mcap (sha256 `{env.get('bag_hypha_sha256', 'n/a')[:12]}`) for Hypha; the rewritten XYZIRC rosbag2 "
      f"({env.get('bag_ros2_xyzirc_bytes', 'n/a')} bytes, sha256 `{env.get('bag_ros2_xyzirc_sha256', 'n/a')[:12]}`) for ROS 2: the same recording.")
    w(f"- Window: from the snapshot just before the player starts to the snapshot {tail_text(results)} s after it exits (the stack finishes the last inputs); startup and the settle are outside it.")
    w(f"- perf: {perf_text(results)}")
    w("- Parameters: on ROS 2 `verify_params.py` ran once per run, after the tail snapshot (so outside the start-up and the window), and checked every parameter of the files on its node (a run where one did not "
      "arrive is invalid, reason `params`); Hypha reads its TOML directly and has no such step. Hypha's recorder also records the `~/state` of every node, and the "
      "last one of each is read: an input with dropped samples makes a run invalid; ROS 2 has no counterpart (see Dropped inputs).")
    w("- Toolchains:")
    for line in toolchain_lines(env):
        w("  " + line)
    w("- Context switches of a thread that exits during the run are lost with it, so the figures of a process that starts and stops threads are lower bounds. "
      + single_thread_text(layouts) + " A process whose thread count fell between two points is flagged in the table of runs.")
    w(f"- CPU time is read from /proc/<pid>/stat in clock ticks and converted with {meta['clk_tck']} ticks per second (USER_HZ of Linux). The peak CPU is the largest "
      "rate between two consecutive points of the window (the 1 Hz samples and the snapshots, pairs closer than 0.5 s left out): a rate over about one second, "
      "not an instantaneous peak. The PSS and RSS sums of a scope that includes the player (everything) are over the processes alive at each point: the player is gone "
      "at the end and tail points.")
    w("- ROS 2 outputs are recorded as sqlite3 and Hypha's as mcap; the recorders are outside the stack totals but inside the container totals.")
    w("- Left out of both sides: the occupancy grid map, the camera chain (decompress, rectify, resize, YOLOX for three cameras) and the camera lidar fusion. "
      "The ROS 2 image has the ten Autoware packages of the lidar and localization path and two adapters, no counterpart of those nodes; the comparison covers "
      f"the {node_count_text(layouts)} nodes of `compare/autoware/hypha/nodes.txt`.")
    pool = pool_text(layouts)
    if pool:
        w(pool)
    w("")
    beyond = beyond_sections(meta["params_table"] or "")
    w("### What the ROS 2 nodes do beyond the ports")
    w("")
    if beyond:
        for node, items in beyond:
            w(f"**{node}**")
            for item in items:
                w(f"- {item}")
            w("")
    else:
        w("n/a: the parameter table was not generated (see `params.py --table --image <tag>`).")
        w("")
    w("### Parameters (`params.py --table`)")
    w("")
    if meta["params_table"]:
        for line in meta["params_table"].splitlines():
            w(("#" + line) if line.startswith("#") else line)  # one level down
    else:
        w("n/a: not generated for this report.")
    w("")
    return "\n".join(out)


def params_table_text(series: Path, config: Path, image: str | None):
    command = [sys.executable, str(HERE / "params.py"), "--table"] + (["--image", image] if image else []) + [str(config)]
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=300)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return done.stdout if done.returncode == 0 and done.stdout.strip() else None


CHECK_RUN_REASONS = 3  # the exit code of --check-run when the run has reasons; 0 none, 2 usage or a crash, 1 is what an uncaught exception would give


def check_run(series: Path, run_dir_name: str, layout: str):
    """The reasons (codes) that make one run invalid and need no other run: load_run's, that is everything but `count` (which compares the output counts of all runs)."""
    run, _ = load_run(Path(series), layout, run_dir_name, None, None)
    return run["reasons"]


def main(argv=None) -> int:
    if argv is None:
        argv = sys.argv[1:]
    if argv[:1] == ["--check-run"]:
        # report.py --check-run <series dir> <run dir name> <layout>: prints `<code>\t<text>` per reason of that run alone, exit 0 when there is none, 3 when there is one, 2 on usage or an exception (traceback on stderr)
        if len(argv) != 4 or argv[3] not in LAYOUTS:
            sys.stderr.write("usage: report.py --check-run <series dir> <run dir name> <hypha|composable|multiprocess>\n")
            return 2
        try:
            reasons = check_run(Path(argv[1]), argv[2], argv[3])
        except Exception:  # a crash must not look like "reasons found" (1, what an uncaught exception exits with) or like a clean run: 2, with the traceback on stderr
            import traceback
            traceback.print_exc()
            return 2
        for r in reasons:
            sys.stdout.write(f"{r['code']}\t{r['text']}\n")
        return CHECK_RUN_REASONS if reasons else 0
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("series", type=Path)
    parser.add_argument("--params-table", type=Path, help="the output of params.py --table, from a file (default: made here)")
    parser.add_argument("--no-params-table", action="store_true")
    parser.add_argument("--image", help="the ROS 2 image whose upstream defaults the parameter table lists (default: the one of meta.env, when docker has it)")
    args = parser.parse_args(argv)
    if not args.series.is_dir():
        parser.error(f"{args.series} is not a directory")
    table = None
    if args.params_table:
        table = read_text(args.params_table)
    elif not args.no_params_table:
        image = args.image or (read_env(args.series / "meta.env") or {}).get("ros2_image")
        have = False
        if image:
            try:
                have = subprocess.run(["docker", "image", "inspect", image], capture_output=True, timeout=60).returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                have = False
        table = params_table_text(args.series, HERE.parent.parent / "systems" / "autoware" / "config", image if have else None)
    results = analyse(args.series, table)
    # the raw per-run rows carry everything but the decoded outputs
    (args.series / "results.json").write_text(json.dumps(results, indent=1, sort_keys=False, default=str) + "\n")
    sys.stdout.write(render(results) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
