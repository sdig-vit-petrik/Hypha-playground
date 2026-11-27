#!/usr/bin/env bash
# usage (inside a container): run_side.sh
#
# Runs one run of a comparison in /work/<RUN>: the node on NODE_CPUS, the probe on PROBE_CPUS,
# and sample_process.sh on the node for the DURATION_S seconds after the probe starts sending.
# The node's output goes, line by line, to node.log, the probe's rows to output.csv, the
# samples to cpu.txt.
#
# Environment: RUN, INPUT (the input file), NODE_CMD, PROBE_CMD (the probe's program; it takes
# <input.csv> <output.csv> <rate_hz> <started_file>), RATE_HZ, DURATION_S, NODE_CPUS, PROBE_CPUS, and
# MASTER_CMD, a command that starts what the node needs first (ROS 1: roscore) and returns
# when it is ready; it runs on PROBE_CPUS. With SIM_TIME set the node runs on simulated time and
# the probe drives the clock: the master and the node are told (compare/ros/start-master.sh sets
# /use_sim_time; the Hypha node gets HYPHA_USE_SIM_TIME=1, which the probe, as the clock driver,
# must not have).
#
# The *_CMD variables are a program and its arguments: they split into words.
# shellcheck disable=SC2086
set -euo pipefail

mkdir -p "/work/$RUN"
cd "/work/$RUN"
rm -f started
cp /proc/loadavg loadavg.txt

if [ -n "${MASTER_CMD:-}" ]; then
  taskset -c "$PROBE_CPUS" $MASTER_CMD > master.log 2>&1
fi

taskset -c "$NODE_CPUS" env ${SIM_TIME:+HYPHA_USE_SIM_TIME=1} stdbuf -oL -eL $NODE_CMD > node.log 2>&1 &
node=$!
taskset -c "$PROBE_CPUS" $PROBE_CMD "$INPUT" output.csv "$RATE_HZ" started > probe.log 2>&1 &
probe=$!

while [ ! -e started ]; do
  kill -0 "$probe" 2> /dev/null || { cat probe.log >&2; exit 1; }
  sleep 0.05
done
/repo/compare/sample_process.sh "$node" "$DURATION_S" cpu.txt
wait "$probe"
kill "$node"
wait "$node" || true
