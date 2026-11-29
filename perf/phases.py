#!/usr/bin/env python3
"""Which mechanism of a node's loop the CPU goes to: the samples of perf/attribute.py --stacks, by bucket.

usage: perf/phases.py <stacks.jsonl>... [--per-node]

A sample goes to the first bucket of BUCKETS, in that order, that a frame anywhere in its stack matches: the probe of
the housekeeping first, because it calls into iceoryx2 code that other buckets would claim. A sample that matches none
is the step's own code (application) when its first frame outside the system libraries is in the node's executable and
not `hypha::`, the SDK headers when it is `hypha::`, and the rest of Hypha's dispatch when it is libhypha_ffi.
The patterns are the function names of Hypha 779167ad and iceoryx2 0.10.1: check them after a refactoring.
"""
import collections
import json
import re
import sys

BUCKETS = [
    ("graph probe (topic housekeeping)", r"Iox2Transport\$GT\$::live_publishers|schema::topic_records|topic_streams"),
    ("upstream hold outside the lockstep", r"UpstreamHold::settle"),
    ("service poll per step", r"CycleServices::begin|ServerCore::receive|drop_abandoned"),
    ("publish wake-up (notifier sendto)", r"Notifier\$LT\$Service\$GT\$::__internal_notify|UnixDatagramSender"),
    ("loan (emission_reserve)", r"Iox2Publisher::loan|emission_reserve"),
    ("send (rest of send_frame)", r"send_frame"),
    ("receive and drain of inputs", r"drain_sources|receive_current|try_receive|validate_integrity|drain_sim_clock"),
    ("listener drain (recvfrom)", r"mark_ready|UnixDatagramReceiver"),
    ("the wait (select)", r"FileDescriptorSet::wait|posix_select"),
    ("node state and introspection", r"hypha_node::node_state|hypha_node::introspection"),
    ("logging", r"hypha_log|log::__private"),
]
PATTERNS = [(name, re.compile(pattern)) for name, pattern in BUCKETS]
SYSTEM_LIBS = ("libsystem_", "libc++", "libdyld", "dyld", "?")


def bucket_of(frames):
    for name, pattern in PATTERNS:
        if any(pattern.search(function) for function, _ in frames):
            return name
    for function, binary in frames:
        if binary.startswith(SYSTEM_LIBS):
            continue
        if binary.startswith("libhypha_ffi"):
            return "Hypha: the rest of dispatch, timers, cycle bookkeeping"
        if function.startswith("hypha::"):
            return "Hypha C++ SDK headers (capture, stage, codecs)"
        return "application (the step's code, its libraries)"
    return "system only"


def main():
    paths = [arg for arg in sys.argv[1:] if not arg.startswith("--")]
    if not paths:
        sys.exit(__doc__)
    totals = collections.Counter()
    nodes = collections.defaultdict(collections.Counter)
    for path in paths:
        for line in open(path):
            node, _, weight, frames = json.loads(line)
            bucket = bucket_of(frames)
            totals[bucket] += weight
            nodes[node][bucket] += weight
    all_weight = sum(totals.values())
    for bucket, weight in totals.most_common():
        print(f"{bucket:56s} {100 * weight / all_weight:5.1f}%")
    if "--per-node" in sys.argv:
        for node, counter in nodes.items():
            node_weight = sum(counter.values())
            print(f"\n{node} ({node_weight / 1e6:.0f} ms sampled)")
            for bucket, weight in counter.most_common(8):
                print(f"  {bucket:54s} {100 * weight / node_weight:5.1f}%")


if __name__ == "__main__":
    main()
