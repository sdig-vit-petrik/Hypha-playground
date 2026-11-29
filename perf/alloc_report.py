#!/usr/bin/env python3
"""The report of perf/allocations.sh: each process's heap allocations per second in steady state, by owner and call site.

usage: perf/alloc_report.py <alloc directory> [--after SECONDS] [--period SECONDS] [--top N] [--depth N]

perf/alloccount.c writes snapshot n of a process at (n + 1) × period seconds after it started. The rates are the difference
of the first snapshot at or after --after (the warm-up) and the process's last one. A site is charged to its first frame
outside the interposer and the system libraries: libhypha_ffi is "hypha-rs", a `hypha::` symbol of the node's binary is
"hypha-cxx", the rest of the binary is "app", another library is "lib". Its frames are symbolized with atos (macOS).
"""
import collections
import glob
import math
import os
import re
import subprocess
import sys


def option(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def load(path):
    images, sites, total = {}, {}, (0, 0)
    for line in open(path):
        fields = line.split()
        if fields[0] == "total":
            total = (int(fields[1]), int(fields[2]))
        elif fields[0] == "image":
            images[int(fields[1])] = (int(fields[2], 16), " ".join(fields[3:]))
        elif fields[0] == "site":
            frames = tuple((int(f.split(":")[0]), int(f.split(":")[1], 16)) for f in fields[3:])
            sites[frames] = int(fields[1])
    return images, sites, total


def symbolize(images, frames, cache):
    by_image = collections.defaultdict(set)
    for image, address in frames:
        if image >= 0 and (image, address) not in cache:
            by_image[image].add(address)
    for image, addresses in by_image.items():
        base, path = images[image]
        addresses = sorted(addresses)
        for i in range(0, len(addresses), 400):
            chunk = addresses[i:i + 400]
            # a return address points after its call: look up the byte before it
            result = subprocess.run(["atos", "-o", path, "-l", hex(base)] + [hex(a - 1) for a in chunk],
                                    capture_output=True, text=True)
            for address, symbol in zip(chunk, result.stdout.splitlines()):
                cache[(image, address)] = re.sub(r"::h[0-9a-f]{16}| \(in [^)]*\)", "", symbol)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    directory = sys.argv[1]
    period = float(option("--period", 10))
    after = float(option("--after", 0))
    top, depth = int(option("--top", 8)), int(option("--depth", 4))
    first_index = max(0, math.ceil(after / period) - 1)

    by_process = collections.defaultdict(dict)
    for path in glob.glob(os.path.join(directory, "*.txt")):
        program, pid, index = os.path.basename(path)[:-4].rsplit(".", 2)
        by_process[(program, pid)][int(index)] = path

    grand = collections.Counter()
    cache = {}
    for (program, pid), snapshots in sorted(by_process.items()):
        last_index = max(snapshots)
        if first_index not in snapshots or last_index <= first_index:
            print(f"\n=== {program} ({pid}): no two snapshots after the warm-up")
            continue
        seconds = (last_index - first_index) * period
        images, last, last_total = load(snapshots[last_index])
        _, first, first_total = load(snapshots[first_index])
        executable = next((p for _, p in images.values() if os.path.basename(p) == program), None)

        def own(frames):
            frames = list(frames)
            while frames and frames[0][0] >= 0 and (images[frames[0][0]][1].endswith("alloccount.dylib")
                                                    or images[frames[0][0]][1].startswith(("/usr/lib", "/System"))):
                frames.pop(0)
            return frames

        delta = {}
        for frames, count in last.items():
            gained = count - first.get(frames, 0)
            if gained > 0:
                delta[tuple(own(frames))] = delta.get(tuple(own(frames)), 0) + gained
        symbolize(images, {f for frames in delta for f in frames[:depth]}, cache)

        def owner(frames):
            if not frames or frames[0][0] < 0:
                return "unknown"
            path = images[frames[0][0]][1]
            if os.path.basename(path).startswith("libhypha_ffi"):
                return "hypha-rs"
            if path == executable:
                return "hypha-cxx" if re.match(r"^(void |bool )?hypha::", cache.get(frames[0], "")) else "app"
            return "lib"

        owners = collections.Counter()
        sites = collections.Counter()
        for frames, count in delta.items():
            who = owner(frames)
            owners[who] += count
            sites[(who, " <- ".join(cache.get(f, hex(f[1]))[:70] for f in frames[:depth]))] += count
        grand.update({who: count / seconds for who, count in owners.items()})
        print(f"\n=== {program} ({pid}): {(last_total[0] - first_total[0]) / seconds:.0f} allocations/s over {seconds:.0f} s")
        for who, count in owners.most_common():
            print(f"  {who:10s} {count / seconds:10.1f}/s")
        for (who, site), count in sites.most_common(top):
            print(f"    {count / seconds:9.1f}/s  [{who}] {site}")
    print("\n=== all processes")
    for who, rate in grand.most_common():
        print(f"  {who:10s} {rate:10.1f}/s")


if __name__ == "__main__":
    main()
