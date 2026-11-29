#!/usr/bin/env python3
"""Who spends the CPU: the on-CPU samples of an Instruments Time Profiler export, charged to Hypha, the application and
libraries, for the processes of one run of perf/run.sh.

usage: perf/attribute.py <time-profile.xml> <run directory> [--stacks <out.jsonl>] [--top N]

A sample (a running thread, 1 ms of weight) is charged to the first frame from the leaf that is outside /usr/lib and
/System: libhypha_ffi is "hypha-rs" (the Rust runtime, with its std and iceoryx2), a `hypha::` symbol in the node's
binary is "hypha-cxx" (the SDK headers and the generated codecs), the rest of the binary is "app", another library (PCL,
MuJoCo, KDL) is "lib". The system function under a Hypha frame (a system call, memcpy, malloc) is listed too.

Each process's sampled CPU is checked against what it used by its own count (warm.txt to end.txt of the run). The samples
normally see 50-90% of it; a 1 kHz loop that locks in phase with the profiler's timer shows several times more, and its
shares are then wrong (perf/README.md). Absolute numbers come from the own count, not from the samples.
--stacks writes one JSON line per sample (node, time, weight, frames from the leaf) for perf/phases.py and perf/callers.py.
"""
import collections
import json
import re
import sys
import xml.etree.ElementTree as ET

SYSTEM = ("/usr/lib", "/System")


def parse_args(argv):
    opts = {"top": "12", "stacks": None}
    files = []
    i = 0
    while i < len(argv):
        if argv[i].startswith("--"):
            opts[argv[i][2:]] = argv[i + 1]
            i += 2
        else:
            files.append(argv[i])
            i += 1
    if len(files) != 2:
        sys.exit(__doc__)
    return files[0], files[1], opts


def snapshot(path):
    """name -> (pid, cpu ns by the process's own count), and the time of the snapshot."""
    rows, at = {}, None
    for line in open(path):
        fields = line.split()
        if fields[0] == "#":
            at = float(fields[2])
        elif len(fields) >= 7 and fields[1].isdigit() and fields[3] != "gone":
            rows[fields[0]] = (int(fields[1]), int(fields[5]) + int(fields[6]))
    return rows, at


def owner_of(frames):
    """The owner and symbol of a sample, and the system leaf under it."""
    leaf = None
    for name, (binary, path) in frames:
        if path.startswith(SYSTEM) or not path:
            leaf = leaf or f"{binary}:{name[:60]}"
            continue
        if binary.startswith("libhypha_ffi"):
            return "hypha-rs", name, leaf
        if not binary.startswith("lib") and not binary.endswith(".dylib"):  # the node's executable
            return ("hypha-cxx" if re.match(r"^(void |bool |auto )?hypha::", name) else "app"), name, leaf
        return "lib", name, leaf
    return "system", leaf or "?", None


def main():
    xml_path, run, opts = parse_args(sys.argv[1:])
    warm, warm_at = snapshot(f"{run}/warm.txt")
    end, end_at = snapshot(f"{run}/end.txt")
    wanted = {pid: name for name, (pid, _) in warm.items()}
    stacks = open(opts["stacks"], "w") if opts["stacks"] else None

    ids = {}

    def ref(el):
        return ids.get(el.get("ref")) if el is not None and el.get("ref") else None

    def text(el):
        value = ref(el)
        if value is None and el is not None:
            value = el.text
            ids[el.get("id")] = value
        return value

    def binary(el):
        value = ref(el)
        if value is None and el is not None:
            value = (el.get("name") or "?", el.get("path") or "")
            ids[el.get("id")] = value
        return value or ("?", "")

    def frame(el):
        value = ref(el)
        if value is None:
            value = (re.sub(r"::h[0-9a-f]{16}$", "", el.get("name") or "?"), binary(el.find("binary")))
            ids[el.get("id")] = value
        return value

    def backtrace(el):
        if el is None:
            return []
        value = ref(el)
        if value is None:
            value = [frame(f) for f in el.findall("frame")]
            ids[el.get("id")] = value
        return value

    def pid(el):
        if el is None:
            return None
        value = ref(el)
        if value is None:
            pid_el = el.find("pid")
            value = int(pid_el.text) if pid_el is not None and pid_el.text else None
            if pid_el is not None:
                ids[pid_el.get("id")] = value
            ids[el.get("id")] = value
        return value

    procs = {}
    for _, el in ET.iterparse(xml_path, events=("end",)):
        if el.tag != "row":
            continue
        thread = el.find("thread")
        if thread is not None and thread.get("ref") is None:
            text(thread.find("tid"))
            pid(thread.find("process"))
            ids[thread.get("id")] = True
        process = pid(el.find("process"))
        t = int(text(el.find("sample-time")) or 0)
        weight = int(text(el.find("weight")) or 1_000_000)
        bt = el.find("tagged-backtrace")
        frames = backtrace(bt if bt is not None else el.find("backtrace"))
        el.clear()
        if process not in wanted:
            continue
        name = wanted[process]
        proc = procs.setdefault(name, {"owner": collections.Counter(), "funcs": collections.defaultdict(collections.Counter),
                                       "leaves": collections.Counter(), "first": t, "last": t})
        proc["first"], proc["last"] = min(proc["first"], t), max(proc["last"], t)
        owner, symbol, leaf = owner_of(frames)
        proc["owner"][owner] += weight
        proc["funcs"][owner][symbol[:120]] += weight
        if leaf and owner.startswith("hypha"):
            proc["leaves"][f"{owner} -> {leaf}"] += weight
        if stacks:
            stacks.write(json.dumps([name, t, weight, [[f[:160], b[0]] for f, (b, _) in frames]]) + "\n")

    top = int(opts["top"])
    total = collections.Counter()
    for name, proc in procs.items():
        sampled = sum(proc["owner"].values())
        span = max((proc["last"] - proc["first"]) / 1e9, 1e-9)
        own = (end[name][1] - warm[name][1]) / 1e9 / (end_at - warm_at) if name in end else None
        hypha = proc["owner"]["hypha-rs"] + proc["owner"]["hypha-cxx"]
        total.update(proc["owner"])
        print(f"\n=== {name}: {100 * sampled / 1e9 / span:.2f}% of a core sampled"
              + (f", {100 * own:.2f}% by its own count" if own is not None else "")
              + f"; Hypha {100 * hypha / sampled:.1f}% of it")
        ratio = sampled / 1e9 / span / own if own else 1.0
        if ratio > 1.5:
            print(f"  !! {ratio:.1f}x more samples than CPU: the profiler locked in phase with the loop; do not trust these shares")
        elif ratio < 0.5:
            print(f"  (the samples cover {100 * ratio:.0f}% of its CPU: few samples; take the shares as rough)")
        for owner in ("hypha-rs", "hypha-cxx", "app", "lib", "system"):
            if proc["owner"][owner]:
                print(f"  {owner:10s} {100 * proc['owner'][owner] / sampled:5.1f}%")
        for owner in ("hypha-rs", "hypha-cxx"):
            for symbol, weight in proc["funcs"][owner].most_common(top):
                print(f"    {100 * weight / sampled:5.1f}%  [{owner}] {symbol}")
        for leaf, weight in proc["leaves"].most_common(top // 2):
            print(f"    {100 * weight / sampled:5.1f}%  {leaf}")
    all_samples = sum(total.values())
    if all_samples:
        print("\n=== the system")
        for owner, weight in total.most_common():
            print(f"  {owner:10s} {100 * weight / all_samples:5.1f}%")


if __name__ == "__main__":
    main()
