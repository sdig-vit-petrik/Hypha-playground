#!/usr/bin/env bash
# usage: perf/allocations.sh <arm6dof|nav2d|autoware> <out> [run seconds, default 40] [warm-up seconds, default 15]
#
# Runs the system with perf/alloccount.c interposed in every node (DYLD_INSERT_LIBRARIES, macOS): each process writes its
# count of heap allocations by call stack every ALLOC_SNAP_S seconds (default 10) into <out>/alloc/. Then
# <out>/allocations.txt: each node's allocations per second between the first snapshot after the warm-up and the last
# one, by owner (Hypha's Rust runtime, its C++ headers, the application) and by call site (perf/alloc_report.py).
# The counting slows every allocation: take rates from it, not CPU.
set -euo pipefail

system=$1 out=$2 seconds=${3:-40} warmup=${4:-15}
perf=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
period=${ALLOC_SNAP_S:-10}
mkdir -p "$out" && out=$(cd -- "$out" && pwd -P)
rm -rf "$out/alloc" && mkdir -p "$out/alloc"
interposer=$("$perf/tool.sh" alloccount)
WRAP_ENV="DYLD_INSERT_LIBRARIES=$interposer ALLOC_DIR=$out/alloc ALLOC_SNAP_S=$period ${WRAP_ENV:-}" \
    "$perf/run.sh" "$system" "$seconds" "$out" "$warmup" > "$out/run.out" 2>&1
cat "$out/run.out" >&2
python3 "$perf/alloc_report.py" "$out/alloc" --after "$warmup" --period "$period" | tee "$out/allocations.txt"
