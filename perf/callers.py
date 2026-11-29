#!/usr/bin/env python3
"""Who calls a function: the Hypha frames above the frames that match a pattern, in the samples of perf/attribute.py.

usage: perf/callers.py <stacks.jsonl> <regex> [--node NAME] [--depth N] [--top N]

For each process, the share of its samples whose stack holds a frame that matches <regex> (the frame nearest the leaf
counts), and the most common chains from that frame towards main through libhypha_ffi and `hypha::` frames (--depth of
them, default 6). Examples: 'open_existing|read_dir' (file system work in steady state), 'memmove|memcpy|bzero' (copies),
'finish_grow|malloc' (allocations), 'toml::de'.
"""
import collections
import json
import re
import sys


def option(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    path, pattern = sys.argv[1], re.compile(sys.argv[2])
    node_only = option("--node", None)
    depth, top = int(option("--depth", 6)), int(option("--top", 10))
    totals = collections.Counter()
    hits = collections.Counter()
    chains = collections.defaultdict(collections.Counter)
    for line in open(path):
        node, _, weight, frames = json.loads(line)
        if node_only and node != node_only:
            continue
        totals[node] += weight
        for i, (function, _) in enumerate(frames):
            if pattern.search(function):
                hits[node] += weight
                above = [f for f, binary in frames[i + 1:] if binary.startswith("libhypha_ffi") or f.startswith("hypha::")]
                chains[node][" <- ".join(f[:70] for f in [function] + above[:depth])] += weight
                break
    for node in totals:
        if hits[node]:
            print(f"\n== {node}: {100 * hits[node] / totals[node]:.1f}% of its samples match {pattern.pattern!r}")
            for chain, weight in chains[node].most_common(top):
                print(f"  {100 * weight / totals[node]:5.1f}%  {chain}")


if __name__ == "__main__":
    main()
