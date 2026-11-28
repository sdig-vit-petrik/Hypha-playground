#!/usr/bin/env bash
# Usage: record.sh [file.mcap] [seconds]
# Runs the closed loop once (ur5e_sim, ur5e_control, robot_state_publisher, as in launch/ur5e_demo.toml) on a
# domain of its own, so that a running demo is not touched, and records what test/test_ur5e_replay.cpp replays:
# /joint_command (the controller's output, the plant's input) and /joint_states (the plant's output).
# The recorder is started first, on topics named without a wildcard, so that it is a subscriber of each from the
# start; the clock is paced to the wall clock (config/ur5e_sim.toml), so that it keeps up at 1 kHz. It records
# for the seconds named (default 14 of wall time: under load the paced clock lags, so it is 10 s of sim time or a few more), then everything is stopped with SIGTERM.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
dir=$(cd -- "$here/.." && pwd -P)
root=$dir/../..
out=${1:-$dir/fixtures/closed_loop.mcap}
seconds=${2:-14}
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-ur5e_record}"
export PATH="$root/build/ur5e_demo:$root/build/robot_state_publisher:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

logs=${RECORD_LOGS:-$(mktemp -d)}   # the logs of the three nodes
mkdir -p "$logs"
mkdir -p "$(dirname "$out")"
rm -f "$out"
cd "$dir"
pids=()
trap 'kill -TERM "${pids[@]}" 2>/dev/null || true' EXIT

hypha record --topics /joint_command /joint_states --output "$out" --compression zstd &
recorder=$!
pids+=("$recorder")
sleep 2
HYPHA_USE_SIM_TIME=1 ur5e_control config/ur5e_control.toml > "$logs/ur5e_control.log" 2>&1 & pids+=($!)
HYPHA_USE_SIM_TIME=1 robot_state_publisher config/robot_state_publisher.toml > "$logs/robot_state_publisher.log" 2>&1 & pids+=($!)
sleep 1
ur5e_sim config/ur5e_sim.toml > "$logs/ur5e_sim.log" 2>&1 & pids+=($!)
sleep "$seconds"
kill -TERM "${pids[@]:1}" 2>/dev/null || true
sleep 1
kill -TERM "$recorder"
wait "$recorder" || true
ls -l "$out"
echo "logs: $logs"
