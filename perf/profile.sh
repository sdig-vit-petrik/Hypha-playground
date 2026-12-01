#!/usr/bin/env bash
# usage: perf/profile.sh <arm6dof|nav2d|autoware> <out> [run seconds, default 60] [warm-up seconds, default 15]
#
# Runs the system with perf/run.sh and records an Instruments Time Profiler trace of all processes while it runs (xctrace,
# macOS). Writes, next to the run's files in <out>:
#   profile.trace      the trace, for Instruments
#   attribution.txt    each node's CPU by owner: Hypha's Rust runtime, its C++ headers, the application (perf/attribute.py)
#   phases.txt         the CPU of every node by mechanism: wait, wake-ups, probe, loans, step (perf/phases.py)
#   stacks.jsonl       every sample's stack, for perf/callers.py
# The trace starts PROFILE_AT seconds after the run (default the warm-up and 5 s) and lasts PROFILE_S (default the rest of
# the run less 5 s). Other variables: those of perf/run.sh.
set -euo pipefail

system=$1 out=$2 seconds=${3:-60} warmup=${4:-15}
perf=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
at=${PROFILE_AT:-$((warmup + 5))}
length=${PROFILE_S:-$((seconds - 10))}
mkdir -p "$out" && out=$(cd -- "$out" && pwd -P)
rm -rf "$out/profile.trace"

"$perf/run.sh" "$system" "$seconds" "$out" "$warmup" > "$out/run.out" 2>&1 &
runner=$!
sleep "$at"
xctrace record --template 'Time Profiler' --all-processes --time-limit "${length}s" --output "$out/profile.trace" > "$out/xctrace.out" 2>&1
wait $runner || true
xctrace export --input "$out/profile.trace" --xpath '/trace-toc/run[@number="1"]/data/table[@schema="time-profile"]' > "$out/profile.xml"
python3 "$perf/attribute.py" "$out/profile.xml" "$out" --stacks "$out/stacks.jsonl" > "$out/attribution.txt"
python3 "$perf/phases.py" "$out/stacks.jsonl" --per-node > "$out/phases.txt"
rm -f "$out/profile.xml"
cat "$out/run.out" >&2
echo "$out/attribution.txt, $out/phases.txt"
