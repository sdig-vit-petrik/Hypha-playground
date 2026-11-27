#!/usr/bin/env bash
# usage (repository root, port built with scripts/build.sh): ports/robot_localization/test/performance.sh [seconds]
#
# Runs ekf_localization_node on test/performance.toml (30 Hz) with the synthetic odometry (50 Hz) and IMU
# (100 Hz) of test/synthetic_inputs.cpp for [seconds] (default 20), and measures it with the Hypha tools and ps:
#   output rate        `hypha topic hz /odometry/filtered`, and the rows of `hypha topic echo -p`
#   input to output    for each input sample (its header.stamp, from `echo -p` of /perf/odom and /perf/imu), the
#                      first output whose header.stamp is not before it: output %time minus the input stamp
#   CPU, memory        `ps -o %cpu=,rss=` of the node, once a second
#   lost or refused    `hypha topic echo /ekf_localization_node/state` (dropped, rejected, undecodable, steps)
# The results are in the output directory (default build/robot_localization/performance) and summarised.
set -euo pipefail

seconds="${1:-20}"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
build="$root/build/robot_localization"
hypha="$root/.sdk/bin/hypha"
out="$build/performance"
mkdir -p "$out"
export HYPHA_DOMAIN=port_robot_localization_perf
"$hypha" clean > /dev/null 2>&1 || true

echo "load average at the start: $(uptime | sed 's/.*load averages*: //')"
"$build/ekf_localization_node" "$root/ports/robot_localization/test/performance.toml" > "$out/node.log" 2>&1 &
node=$!
sleep 2
"$build/ekf_synthetic_inputs" "$seconds" > "$out/inputs.log" 2>&1 &
inputs=$!
sleep 2
captures=()
for topic in /odometry/filtered /perf/odom /perf/imu; do
  timeout "$((seconds - 3))" "$hypha" topic echo -p "$topic" > "$out/$(basename "$topic").csv" 2>/dev/null &
  captures+=("$!")
done
timeout "$((seconds - 3))" "$hypha" topic hz /odometry/filtered --window 100 > "$out/hz.txt" 2>&1 &
captures+=("$!")
rm -f "$out/ps.txt"
for _ in $(seq 1 "$((seconds - 4))"); do
  ps -o %cpu=,rss= -p "$node" >> "$out/ps.txt"
  sleep 1
done
wait "$inputs" || true
"$hypha" topic echo /ekf_localization_node/state --count 1 > "$out/state.txt" 2>&1 || true
wait "${captures[@]}" || true
kill -TERM "$node" 2>/dev/null || true
wait "$node" 2>/dev/null || true

python3 - "$out" <<'PY'
import csv, statistics, sys
out = sys.argv[1]
def rows(name):
    with open(f"{out}/{name}.csv") as f:
        return [r for r in csv.DictReader(f) if r["%time"].isdigit()]
filtered, odom, imu = rows("filtered"), rows("odom"), rows("imu")
def stamp(r): return int(r["header.stamp.secs"]) * 10**9 + int(r["header.stamp.nsecs"])
outs = sorted((stamp(r), int(r["%time"])) for r in filtered)
span = (outs[-1][1] - outs[0][1]) / 1e9
print(f"output messages {len(outs)} in {span:.2f} s: {(len(outs) - 1) / span:.2f} Hz")
for name, data in (("odom", odom), ("imu", imu)):
    s = (int(data[-1]["%time"]) - int(data[0]["%time"])) / 1e9
    print(f"input {name}: {len(data)} samples in {s:.2f} s: {(len(data) - 1) / s:.2f} Hz")
lat, unmatched = [], 0
for data in (odom, imu):
    for r in data:
        s = stamp(r)
        for st, t in outs:
            if st >= s:
                lat.append((t - s) / 1e6)
                break
        else:
            unmatched += 1
lat.sort()
print(f"input to output ms: n {len(lat)} median {statistics.median(lat):.1f} p99 {lat[int(len(lat) * .99)]:.1f} worst {lat[-1]:.1f} (no output after {unmatched})")
cpu = [float(l.split()[0]) for l in open(f"{out}/ps.txt")]
rss = [int(l.split()[1]) for l in open(f"{out}/ps.txt")]
print(f"node CPU % median {statistics.median(cpu):.1f} max {max(cpu):.1f}; rss KB median {statistics.median(rss):.0f} max {max(rss)}")
PY
cat "$out/hz.txt" | tail -2
grep -E "dropped|rejected|undecodable|steps|missed_periods|max_step|overruns|output_drops" "$out/state.txt" | sort | uniq -c
cat "$out/inputs.log" | tail -1
echo "load average at the end: $(uptime | sed 's/.*load averages*: //')"
