#!/usr/bin/env bash
# The reduced Hypha stack (nodes.txt) on the first seconds of the Isuzu bag, in the builder container, open loop: the twelve nodes, then the player;
# prints the rates of the tracking objects and the EKF's odometry (`hypha topic hz`). Exit 1 when an output is silent or a node is gone.
#   run.sh (beside this file) starts it:  compare/autoware/hypha/run.sh [seconds of the bag, default 20]
# Inside the container (the SDK volume at /sdk, the repository at /repo, read only; the executables built by build.sh):
#   SDK=/sdk/<commit> BAG=<mcap> OUT=<dir> /repo/compare/autoware/hypha/smoke.sh [seconds]
#
# The nodes are started directly (no hypha launch) in /repo/systems/autoware, with perf/run.sh's environment (HYPHA_USE_SIM_TIME=1 HYPHA_OPEN_LOOP=1), and
# the player is perf/run.sh's, with /clock chunks of 10 ms (a /clock of 100 Hz, as on the ROS 2 side): HYPHA_OPEN_LOOP=1 hypha play --clock --chunk 10
# --rate 1 --topics <the five>. The output topics are those of compare/autoware/ros2/launch/topics.py.
seconds="${1:-20}"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../../.." && pwd)"
sdk="${SDK:?SDK=/sdk/<commit>}"
bag="${BAG:-/bag/isuzu-localization-bag1.mcap}"
out="${OUT:-/tmp/smoke-hypha}"
build="$sdk/playground/build"
mkdir -p "$out"

export PATH="$sdk/prefix/bin:$build/autoware/app:$PATH"
for dir in "$build"/*/; do PATH="$PATH:${dir%/}"; done
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-compare_autoware}"
unset HYPHA_USE_SIM_TIME HYPHA_OPEN_LOOP

TRACKING=/perception/object_recognition/tracking/objects
KINEMATIC=/localization/kinematic_state

names=()
pids=()
cleanup() {
  # nothing to stop when the script ended before a node started (an empty array is not a valid argument list for kill)
  [ "${#pids[@]}" -gt 0 ] || return 0
  kill -INT "${pids[@]}" 2>/dev/null
  sleep 2
  kill -KILL "${pids[@]}" 2>/dev/null
}
trap cleanup EXIT

cd "$repo/systems/autoware" || exit 1
status=0
while read -r name executable config; do
  case "$name" in ''|'#'*) continue ;; esac
  if ! command -v "$executable" > /dev/null; then echo "no $executable: run build.sh" >&2; exit 2; fi
  HYPHA_USE_SIM_TIME=1 HYPHA_OPEN_LOOP=1 "$executable" "$repo/$config" > "$out/$name.log" 2>&1 &
  names+=("$name"); pids+=($!)
done < "$here/nodes.txt"
echo "nodes started: ${#pids[@]}"
sleep 4

HYPHA_OPEN_LOOP=1 hypha play --input "$bag" --clock --chunk 10 --rate 1 --topics /tf_static /lvx_client/gsof/ins_solution_49 \
  /lvx_client/gsof/ins_solution_rms_50 /sensing/imu/imu_data /sensing/lidar/concatenated/pointcloud > "$out/player.log" 2>&1 &
player=$!
names+=(player); pids+=("$player")
sleep 4
# the rates are measured over `seconds - 6` s, and for at least 1 s: `timeout` and `sleep` take a positive window, so a short run (6 s or less) would break
window=$((seconds - 6))
[ "$window" -ge 1 ] || window=1
timeout "$((window + 5))" hypha topic hz "$TRACKING" --window 50 > "$out/hz_tracking.txt" 2>&1 &
timeout "$((window + 5))" hypha topic hz "$KINEMATIC" --window 200 > "$out/hz_kinematic.txt" 2>&1 &
sleep "$window"

echo "== rates (last line of each hz run)"
for f in tracking kinematic; do
  line="$(grep -iE "rate|hz" "$out/hz_$f.txt" | tail -n 1)"
  echo "$f: ${line:-NO MESSAGES}"
  [ -z "$line" ] && status=1
done
for i in "${!pids[@]}"; do
  kill -0 "${pids[$i]}" 2>/dev/null || { echo "${names[$i]} is gone (its log: $out/${names[$i]}.log)"; status=1; }
done
exit "$status"
