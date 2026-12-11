#!/usr/bin/env python3
"""The sampler of the Autoware comparison: the same fields on both sides (ROS 2 and Hypha), read from /proc and the cgroup of the container.

    sample.py --pids <file> --cgroup /sys/fs/cgroup --period 1 --out samples.jsonl --until <file>
    sample.py --pids <file> --cgroup /sys/fs/cgroup --once --label ready --out snapshots.jsonl     (one sample, appended)

<pids file>: one process a line, `<name> <pid> <role> [<hosted nodes, comma separated, or ->]` (role: node, launcher, helper, player, recorder, sampler;
`#` starts a comment). It is read again at every sample, so the runner may add the player and the recorder later. A line that does not parse is skipped.

One JSON object a line:
  t, mono                    time.time() and time.monotonic() of the sample; label (with --once)
  processes.<name>           role, pid, alive and, summed over /proc/<pid>/task/*: voluntary_ctxt_switches, nonvoluntary_ctxt_switches, threads (the
                             tasks read); utime and stime in clock ticks (of /proc/<pid>/stat: the process's own, which keeps the time of threads
                             that exited, as the sum over the tasks would not); rss_kb (VmRSS); pss_kb, uss_kb (Private_Clean + Private_Dirty),
                             pss_shmem_kb of smaps_rollup, null where it is not readable. PSS counts the shared pages a process touched, divided by
                             the processes that map them: the shared memory of Hypha (iceoryx2 in /dev/shm) is in it, once over all processes.
  container                  cpu_pressure ({some, full: {avg10, avg60, avg300, total_usec}} of cpu.pressure, PSI; null where the kernel has none: OrbStack's
                             has none), cpu_usage_usec, cpu_user_usec, cpu_system_usec, nr_periods, nr_throttled, throttled_usec (cpu.stat),
                             cpu_steal_ticks and cpu_total_ticks (the first `cpu` line of /proc/stat: the VM's, in clock ticks; steal is its 8th
                             column, null where the line has fewer; total = the first eight columns),
                             mem_sock, mem_kernel, mem_slab, mem_kernel_stack, mem_pagetables (memory.stat: the kernel memory the cgroup is charged,
                             null where the key is not there), sockstat ({page_size, sockets_used, tcp_inuse, tcp_mem_pages, udp_inuse, udp_mem_pages,
                             frag_inuse, frag_memory_bytes, tcp6_inuse, udp6_inuse} of /proc/net/sockstat and sockstat6. The `inuse` counts and the
                             fragment memory are those of the network namespace of the sampler (= of the container); tcp_mem_pages and udp_mem_pages
                             are the kernel's protocol-wide counters: every container of the VM is in them (measured: a socket buffer filled in
                             one container shows in `mem` of another), so read them as a change from the start snapshot. Null for the whole where
                             neither file is readable, a field null where the line lacks it), memory_current,
                             memory_peak (null before kernel 5.19), mem_anon, mem_file, mem_shmem (memory.stat), loadavg [1, 5, 15 min], ctxt
                             (/proc/stat), shm.<dir> {total_kb, used_kb} (statvfs of /dev/shm and of the iceoryx2 directory, where they exist)
Reading is best effort: a thread or a process that exits between the listing and the read is skipped, a file that is not readable is null.
The context switches of a thread that exits during the run are lost with it (the kernel keeps them per thread, and only the sum over live threads is read): processes
that start and stop threads (ROS 2) are undercounted, single-threaded ones (the Hypha nodes) are not. CPU ticks do not have this loss (see above).
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

DEFAULT_SHM = ("/dev/shm", "/tmp/iceoryx2")


def _int(text):
    try:
        return int(text)
    except (TypeError, ValueError):
        return None


def _keyvalue(text, separator=None):
    """`key value` lines (cpu.stat, memory.stat) or `key: value unit` lines (status, smaps_rollup) -> {key: first number}"""
    values = {}
    for line in text.splitlines():
        key, _, rest = line.partition(separator or " ")
        fields = rest.split()
        if fields and key and _int(fields[0]) is not None:
            values[key.strip()] = int(fields[0])
    return values


def _read(path):
    try:
        return Path(path).read_text()
    except OSError:  # includes a vanished file or thread, a permission error and a directory in place of a file
        return None


def _stat_ticks(text):
    """utime, stime of a /proc/<pid>/stat line; the comm (field 2) may hold spaces and parentheses, so split after the last ')'."""
    try:
        fields = text[text.rindex(")") + 2:].split()
        return int(fields[11]), int(fields[12])
    except (ValueError, IndexError):
        return None, None


def read_process(pid, proc):
    base = Path(proc) / str(pid)
    stat = _read(base / "stat")
    if stat is None:
        return {"pid": pid, "alive": False, "utime": None, "stime": None, "voluntary_ctxt_switches": None,
                "nonvoluntary_ctxt_switches": None, "threads": None, "rss_kb": None, "pss_kb": None, "uss_kb": None, "pss_shmem_kb": None}
    utime, stime = _stat_ticks(stat)
    voluntary = nonvoluntary = threads = 0
    try:
        tids = os.listdir(base / "task")
    except OSError:
        tids = []
    for tid in tids:
        status = _read(base / "task" / tid / "status")
        if status is None:  # the thread exited after the listing
            continue
        values = _keyvalue(status, ":")
        voluntary += values.get("voluntary_ctxt_switches", 0)
        nonvoluntary += values.get("nonvoluntary_ctxt_switches", 0)
        threads += 1
    status = _read(base / "status")
    rss = _keyvalue(status, ":").get("VmRSS") if status is not None else None
    rollup = _read(base / "smaps_rollup")
    pss = uss = pss_shmem = None
    if rollup is not None:
        values = _keyvalue(rollup, ":")
        pss = values.get("Pss")
        pss_shmem = values.get("Pss_Shmem")
        if "Private_Clean" in values and "Private_Dirty" in values:
            uss = values["Private_Clean"] + values["Private_Dirty"]
    return {"pid": pid, "alive": True, "utime": utime, "stime": stime, "voluntary_ctxt_switches": voluntary,
            "nonvoluntary_ctxt_switches": nonvoluntary, "threads": threads, "rss_kb": rss, "pss_kb": pss, "uss_kb": uss,
            "pss_shmem_kb": pss_shmem}


def _pressure(text):
    """cpu.pressure: `some avg10=0.00 avg60=0.00 avg300=0.00 total=0` (and `full ...`) -> {kind: {avg10, avg60, avg300, total_usec}}; None without the file"""
    if text is None:
        return None
    result = {}
    for line in text.splitlines():
        fields = line.split()
        if not fields:
            continue
        values = dict(f.split("=", 1) for f in fields[1:] if "=" in f)
        try:
            result[fields[0]] = {"avg10": float(values["avg10"]), "avg60": float(values["avg60"]), "avg300": float(values["avg300"]),
                                 "total_usec": int(values["total"])}
        except (KeyError, ValueError):
            continue
    return result or None


def _cpu_ticks(text):
    """the first `cpu ` line of /proc/stat -> (steal, total of the first eight columns); None where a column is not there"""
    for line in (text or "").splitlines():
        fields = line.split()
        if fields and fields[0] == "cpu":
            values = [_int(f) for f in fields[1:9]]
            if len(values) < 8 or any(v is None for v in values):
                return None, None
            return values[7], sum(values)
    return None, None


def _protocols(text):
    """`TCP: inuse 1 orphan 0 mem 2` lines -> {"TCP": {"inuse": 1, "orphan": 0, "mem": 2}}"""
    result = {}
    for line in (text or "").splitlines():
        name, _, rest = line.partition(":")
        fields = rest.split()
        values = {}
        for key, value in zip(fields[0::2], fields[1::2]):
            if _int(value) is not None:
                values[key] = int(value)
        if name and values:
            result[name.strip()] = values
    return result


def read_sockstat(proc):
    """The socket counters of this process's network namespace (the container's): /proc/net/sockstat and sockstat6. `inuse` and FRAG memory (bytes) are of the
    namespace; TCP and UDP `mem` (pages of page_size) are the kernel's protocol-wide counters, VM-wide. None when neither file is readable."""
    v4, v6 = _read(Path(proc) / "net" / "sockstat"), _read(Path(proc) / "net" / "sockstat6")
    if v4 is None and v6 is None:
        return None
    a, b = _protocols(v4), _protocols(v6)
    try:
        page = os.sysconf("SC_PAGE_SIZE")
    except (ValueError, OSError):
        page = None
    return {"page_size": page,
            "sockets_used": a.get("sockets", {}).get("used"),
            "tcp_inuse": a.get("TCP", {}).get("inuse"), "tcp_mem_pages": a.get("TCP", {}).get("mem"),
            "udp_inuse": a.get("UDP", {}).get("inuse"), "udp_mem_pages": a.get("UDP", {}).get("mem"),
            "frag_inuse": a.get("FRAG", {}).get("inuse"), "frag_memory_bytes": a.get("FRAG", {}).get("memory"),
            "tcp6_inuse": b.get("TCP6", {}).get("inuse"), "udp6_inuse": b.get("UDP6", {}).get("inuse")}


def read_container(cgroup, proc, shm_dirs):
    cgroup, proc = Path(cgroup), Path(proc)
    cpu = _keyvalue(_read(cgroup / "cpu.stat") or "")
    memory = _keyvalue(_read(cgroup / "memory.stat") or "")
    load = (_read(proc / "loadavg") or "").split()
    stat_text = _read(proc / "stat")
    ctxt = _keyvalue(stat_text or "").get("ctxt")
    steal, cpu_total = _cpu_ticks(stat_text)
    shm = {}
    for directory in shm_dirs:
        try:
            st = os.statvfs(directory)
        except OSError:
            continue
        shm[str(directory)] = {"total_kb": st.f_blocks * st.f_frsize // 1024, "used_kb": (st.f_blocks - st.f_bfree) * st.f_frsize // 1024}
    return {
        "cpu_pressure": _pressure(_read(cgroup / "cpu.pressure")),
        "cpu_usage_usec": cpu.get("usage_usec"), "cpu_user_usec": cpu.get("user_usec"), "cpu_system_usec": cpu.get("system_usec"),
        "nr_periods": cpu.get("nr_periods"), "nr_throttled": cpu.get("nr_throttled"), "throttled_usec": cpu.get("throttled_usec"),
        "memory_current": _int((_read(cgroup / "memory.current") or "").strip()),
        "memory_peak": _int((_read(cgroup / "memory.peak") or "").strip()),
        "mem_anon": memory.get("anon"), "mem_file": memory.get("file"), "mem_shmem": memory.get("shmem"),
        "mem_sock": memory.get("sock"), "mem_kernel": memory.get("kernel"), "mem_slab": memory.get("slab"),
        "mem_kernel_stack": memory.get("kernel_stack"), "mem_pagetables": memory.get("pagetables"),
        "loadavg": [float(x) for x in load[:3]] if len(load) >= 3 else None,
        "ctxt": ctxt, "cpu_steal_ticks": steal, "cpu_total_ticks": cpu_total,
        "sockstat": read_sockstat(proc),
        "shm": shm,
    }


def sample(pids, cgroup, proc="/proc", shm_dirs=DEFAULT_SHM):
    """One sample: pids is {name: pid}"""
    return {"t": time.time(), "mono": time.monotonic(),
            "processes": {name: read_process(pid, proc) for name, pid in pids.items()},
            "container": read_container(cgroup, proc, shm_dirs)}


def read_pids(path):
    """-> ({name: pid}, {name: role}); a line that does not parse is skipped, a missing file is empty"""
    pids, roles = {}, {}
    for line in (_read(path) or "").splitlines():
        fields = line.split()
        if len(fields) < 3 or fields[0].startswith("#") or _int(fields[1]) is None:
            continue
        pids[fields[0]] = int(fields[1])
        roles[fields[0]] = fields[2]
    return pids, roles


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--pids", required=True, type=Path)
    parser.add_argument("--cgroup", default="/sys/fs/cgroup", type=Path)
    parser.add_argument("--proc", default="/proc", type=Path)
    parser.add_argument("--shm", action="append", help="a tmpfs to report (default /dev/shm and /tmp/iceoryx2); repeatable")
    parser.add_argument("--period", type=float, default=1.0)
    parser.add_argument("--out", required=True, type=Path, help="JSON lines, appended")
    parser.add_argument("--until", type=Path, help="stop when this file exists")
    parser.add_argument("--once", action="store_true", help="one sample and exit")
    parser.add_argument("--label", help="a label written into the sample (--once)")
    args = parser.parse_args(argv)
    shm = args.shm or DEFAULT_SHM

    def take():
        pids, roles = read_pids(args.pids)
        record = sample(pids, args.cgroup, args.proc, shm)
        for name, role in roles.items():
            record["processes"][name]["role"] = role
        if args.label:
            record["label"] = args.label
        return record

    with open(args.out, "a", buffering=1) as out:
        if args.once:
            out.write(json.dumps(take()) + "\n")
            return 0
        next_at = time.monotonic()
        while True:
            out.write(json.dumps(take()) + "\n")
            if args.until and args.until.exists():
                return 0
            next_at += args.period
            time.sleep(max(0.0, next_at - time.monotonic()))
            if next_at < time.monotonic() - 5 * args.period:  # fell behind (a stopped container): do not burst
                next_at = time.monotonic()


if __name__ == "__main__":
    sys.exit(main())
