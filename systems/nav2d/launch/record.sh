#!/usr/bin/env bash
# Usage: record.sh [file.mcap]
# Runs the mission (launch/nav2d.toml) once and records it with hypha record, to fixtures/mission.mcap or the
# file named: the inputs and outputs of the nodes that test/ replays. The recorder is started first, on topics
# named without a wildcard, so that it is a subscriber of each from the start. It stops when the mission node
# says it is done (or failed, or in 300 s), then the system is taken down. The recorder is stopped with SIGTERM,
# which it finishes the file on as it does on SIGINT (SIGINT is ignored by a job of a script run in the background).
#
# The clock is paced to the wall clock (config/nav2d_sim.toml): a recorder is an observer, and a topic that
# overruns the queue of its subscriber loses samples, which hypha record reports with exit 1.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
dir=$(cd -- "$here/.." && pwd -P)
root=$dir/../..
out=${1:-$dir/fixtures/mission.mcap}
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-nav2d}"
export NAV2D_MISSION_CONFIG=config/nav2d_mission.toml   # the mission that ends: the recorder stops when it does
export PATH="${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

topics=(
  /scan /map /tf /tf_static /odometry/filtered /amcl_pose /ground_truth
  /move_base_simple/goal /move_base/status
  /nav_vel /cmd_vel /safety_lock
  /amcl/state /move_base/state /ekf_localization_node/state
  /nav2d_mission/done /nav2d_mission/failed
)

mkdir -p "$(dirname "$out")"
rm -f "$out"
hypha record --topics "${topics[@]}" --output "$out" --compression zstd &
recorder=$!
trap 'kill -TERM $recorder 2>/dev/null || true; "$here/launch.sh" down > /dev/null 2>&1 || true' EXIT
sleep 2
"$here/launch.sh" up

for _ in $(seq 1 300); do
  if tmux capture-pane -J -t nav2d:nav2d_mission -p -S -200 2>/dev/null | grep -qE "Mission complete|Mission not complete|ended (ABORTED|PREEMPTED)"; then
    break
  fi
  sleep 1
done
tmux capture-pane -J -t nav2d:nav2d_mission -p -S -200 | grep -E "Goal|Mission" || true
sleep 2
kill -TERM $recorder
wait $recorder
ls -l "$out"
