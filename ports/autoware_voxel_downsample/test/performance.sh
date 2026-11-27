#!/usr/bin/env bash
# usage (from the repository root, with the port built): test/performance.sh [seconds] [hz] [points]
#
# Defaults: 20 s, 10 Hz, 100000 points. Runs the node on the bus with the synthetic source
# (test/voxel_source.cpp) in its own domain, and measures it with the Hypha tools, ps and the source:
#
#   source.txt              the source's sends, refused publishes, the outputs it received, and the
#                           input-to-output time of each output (its stamp to its arrival, measured
#                           in the source's subscriber; the node is not instrumented)
#   state.csv               `~/state`, once a second: per cycle the steps, the last and the largest
#                           step in nanoseconds, the missed periods, the overruns, the output drops
#                           and the input drops (inputs0.dropped)
#   ps.txt                  the node's cumulative CPU time and resident memory, once a second
#   hz.txt, bw.txt          `hypha topic hz` and `hypha topic bw` of the output (see the report)
#
# The results are left in build/autoware_voxel_downsample/performance and summarised by summary.py.
# A host that runs other work makes every number preliminary: the load average is printed first.
set -euo pipefail

seconds="${1:-20}"
hz="${2:-10}"
points="${3:-100000}"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
port="$root/ports/autoware_voxel_downsample"
build="$root/build/autoware_voxel_downsample"
hypha="$root/.sdk/bin/hypha"
out="$build/performance"
topic=/voxel_grid_downsample_filter
export HYPHA_DOMAIN=port_autoware_voxel_downsample

mkdir -p "$out"
rm -f "$out"/*.csv "$out"/*.txt "$out"/*.log
echo "load average at the start: $(sysctl -n vm.loadavg)"
echo "logical CPUs: $(sysctl -n hw.logicalcpu)"

"$build/autoware_voxel_downsample" "$port/config/autoware_voxel_downsample.toml" > "$out/node.log" 2>&1 &
npid=$!
sleep 2

# Background jobs of a script ignore SIGINT, so the tools are stopped with SIGTERM.
"$hypha" topic echo -p "$topic/state" > "$out/state.csv" 2>/dev/null &
spid=$!
"$hypha" topic hz "$topic/output" > "$out/hz.txt" 2>&1 &
hzpid=$!
"$hypha" topic bw "$topic/output" > "$out/bw.txt" 2>&1 &
bwpid=$!
sleep 1

(
  for ((i = 0; i < seconds + 1; i++)); do
    echo "$(date +%s.%N) $(ps -o time= -o rss= -p "$npid" 2>/dev/null | tr -s ' ')" >> "$out/ps.txt"
    sleep 1
  done
) &
psloop=$!

"$build/voxel_downsample_source" "$topic/input" "$topic/output" "$seconds" "$hz" "$points" \
  | tee "$out/source.txt"
sleep 2

kill -TERM "$spid" "$hzpid" "$bwpid" "$psloop" 2>/dev/null || true
wait "$spid" "$hzpid" "$bwpid" "$psloop" 2>/dev/null || true
kill -TERM "$npid" 2>/dev/null || true
node_status=0
wait "$npid" || node_status=$?
echo "node exit: $node_status"
echo "load average at the end: $(sysctl -n vm.loadavg)"
