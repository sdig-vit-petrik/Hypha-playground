#!/usr/bin/env bash
# usage: compare/jitter/ekf_paced.sh <ros|hypha> [trace]
#
# The paced run of the robot_localization comparison for one side, as scripts/compare-ros.sh runs it
# (compare/run_side.sh in the same containers, the same CPUs, 30 s of the paced input at 100 Hz), into
# build/jitter/ekf/<side>/. With "trace" the Hypha node runs under compare/jitter/epoll_trace.so (the
# epoll_wait calls of the node go to build/jitter/ekf/epoll-ekf.csv). Needs build/jitter/ekf/input-paced.csv
# (the comparison's build/compare/robot_localization/input-paced.csv) and meta.env of that comparison.
set -euo pipefail

side="$1"
trace="${2:-}"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
commit="$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")"
meta="$root/build/compare/robot_localization/meta.env"
builder="${JITTER_BUILDER:-ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64}"
work="$root/build/jitter/ekf"
sdk="/sdk/$commit"
echo "host_load_1min=$(uptime | sed -E 's/.*load averages?: *//' | awk '{print $1}')" >&2
rm -rf "$work/$side"

if [ "$side" = ros ]; then
  node="$(grep '^ros_node=' "$meta" | cut -d= -f2-)"
  docker run --rm --name hypha-playground-jitter-ekf-ros --cpuset-cpus 2,3,4,5 \
    -v "$root:/repo:ro" -v "$work:/work" \
    -e RUN=ros -e INPUT=/work/input-paced.csv -e RATE_HZ=100 -e DURATION_S=30 -e NODE_CPUS=2,3 -e PROBE_CPUS=4,5 \
    -e "NODE_CMD=$node" -e "PROBE_CMD=python3 /repo/compare/robot_localization/ros_probe.py" \
    -e MASTER_CMD=/repo/compare/ros/start-master.sh hypha-playground-ros:robot_localization /repo/compare/run_side.sh
else
  node="$sdk/playground/build/robot_localization/ekf_localization_node /repo/ports/robot_localization/../../compare/robot_localization/ekf.toml"
  [ -z "$trace" ] || node="env LD_PRELOAD=/jitter/epoll_trace.so EPOLL_TRACE_OUT=/work/epoll-ekf.csv $node"
  docker run --rm --name hypha-playground-jitter-ekf-hypha --cpuset-cpus 2,3,4,5 --shm-size 1g \
    -v hypha-playground-sdk:/sdk:ro -v "$root:/repo:ro" -v "$work:/work" -v "$root/build/jitter:/jitter:ro" \
    -e RUN=hypha -e INPUT=/work/input-paced.csv -e RATE_HZ=100 -e DURATION_S=30 -e NODE_CPUS=2,3 -e PROBE_CPUS=4,5 \
    -e "NODE_CMD=$node" -e "PROBE_CMD=$sdk/probe-robot_localization/hypha_probe" \
    -e HYPHA_DOMAIN=compare "$builder" /repo/compare/run_side.sh
fi
