#!/usr/bin/env bash
# usage (repository root, port built with scripts/build.sh): ports/mrs_trackers/test/performance.sh [seconds]
#
# Runs tracker_host on config/tracker_host.toml with the synthetic UAV of test/synthetic_inputs.cpp (a
# uav_state at 100 Hz, following the commands; the LineTracker is switched on at 1 s and flies a goto) for
# [seconds] (default 20), and measures it with the Hypha tools and ps:
#   output rate        `hypha topic hz tracker_cmd`, and the rows of `hypha topic echo -p`
#   input to output    for each uav_state (its header.stamp, from `echo -p`), the first tracker_cmd whose
#                      header.stamp is not before it: the command's %time minus the input stamp
#   CPU, memory        `ps -o %cpu=,rss=` of the node, once a second
#   step time, lost    `hypha topic echo /uav1_tracker_host/state` (max_step_nanos, dropped, steps, overruns)
# The results are in the output directory (default build/mrs_trackers/performance) and summarised.
set -euo pipefail

seconds="${1:-20}"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
build="$root/build/mrs_trackers"
hypha="$root/.sdk/bin/hypha"
out="$build/performance"
mkdir -p "$out"
export HYPHA_DOMAIN=port_mrs_trackers_perf
"$hypha" clean > /dev/null 2>&1 || true

echo "load average at the start: $(uptime | sed 's/.*load averages*: //')"
"$build/tracker_host" "$root/ports/mrs_trackers/config/tracker_host.toml" > "$out/node.log" 2>&1 &
node=$!
sleep 2
"$build/tracker_synthetic_inputs" "$seconds" > "$out/inputs.log" 2>&1 &
inputs=$!
sleep 4
captures=()
for topic in /uav1/control_manager/tracker_cmd /uav1/estimation_manager/uav_state; do
  timeout "$((seconds - 7))" "$hypha" topic echo -p "$topic" > "$out/$(basename "$topic").csv" 2>/dev/null &
  captures+=("$!")
done
timeout "$((seconds - 7))" "$hypha" topic hz /uav1/control_manager/tracker_cmd --window 100 > "$out/hz.txt" 2>&1 &
captures+=("$!")
rm -f "$out/ps.txt"
for _ in $(seq 1 "$((seconds - 8))"); do
  ps -o %cpu=,rss= -p "$node" >> "$out/ps.txt"
  sleep 1
done
"$hypha" topic echo /uav1_tracker_host/state --count 1 > "$out/state.txt" 2>&1 || true
wait "${captures[@]}" || true
wait "$inputs" || true
kill -TERM "$node" 2>/dev/null || true
wait "$node" 2>/dev/null || true

python3 - "$out" <<'PY'
import csv, statistics, sys
out = sys.argv[1]
def rows(name):
    with open(f"{out}/{name}.csv") as f:
        return [r for r in csv.DictReader(f) if r["%time"].isdigit()]
cmds, states = rows("tracker_cmd"), rows("uav_state")
def stamp(r): return int(r["header.stamp.secs"]) * 10**9 + int(r["header.stamp.nsecs"])
outs = sorted((stamp(r), int(r["%time"])) for r in cmds)
span = (outs[-1][1] - outs[0][1]) / 1e9
print(f"tracker_cmd {len(outs)} in {span:.2f} s: {(len(outs) - 1) / span:.2f} Hz")
s = (int(states[-1]["%time"]) - int(states[0]["%time"])) / 1e9
print(f"uav_state {len(states)} samples in {s:.2f} s: {(len(states) - 1) / s:.2f} Hz")
lat, unmatched = [], 0
for r in states:
    t0 = stamp(r)
    for st, t in outs:
        if st >= t0:
            lat.append((t - t0) / 1e6)
            break
    else:
        unmatched += 1
lat.sort()
print(f"input to output ms: n {len(lat)} median {statistics.median(lat):.2f} p99 {lat[int(len(lat) * .99)]:.2f} worst {lat[-1]:.2f} (no output after {unmatched})")
cpu = [float(l.split()[0]) for l in open(f"{out}/ps.txt")]
rss = [int(l.split()[1]) for l in open(f"{out}/ps.txt")]
print(f"node CPU % median {statistics.median(cpu):.1f} max {max(cpu):.1f}; rss KB median {statistics.median(rss):.0f} max {max(rss)}")
PY
tail -2 "$out/hz.txt"
grep -E "dropped|rejected|undecodable|steps|missed_periods|max_step|overruns|output_drops|age_rej" "$out/state.txt" | sort | uniq -c
tail -1 "$out/inputs.log"
echo "load average at the end: $(uptime | sed 's/.*load averages*: //')"
