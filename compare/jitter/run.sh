#!/usr/bin/env bash
# usage: compare/jitter/run.sh <hypha|sleep|ros> <rate_hz> [seconds]
#
# One run of the jitter measurement in a container as compare-ros.sh runs a node: the node on the
# Docker VM CPUs 2,3 (taskset), the container on 2-5, nothing else running (ROS 1: roscore on 4,5).
# The programs are built into build/jitter by the commands in reports/jitter.md (hypha: bare_cycle
# against the cached SDK volume; ros: ros_timer in the ROS 1 image). Writes build/jitter/<kind>-<rate>.csv
# and prints the host's 1-minute load at the start. Analyse with compare/jitter/analyze.py.
set -euo pipefail

kind="$1"
rate="$2"
seconds="${3:-30}"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
commit="$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")"
builder="${JITTER_BUILDER:-ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64}"
work="$root/build/jitter"
out="/work/$kind-$rate${JITTER_SPIN:+-spin}.csv"
# JITTER_SPIN=1: a nice-19 busy loop on each node CPU, so the VM's CPUs never idle (a diagnostic).
spin=""
[ -z "${JITTER_SPIN:-}" ] || spin='for c in 2 3; do taskset -c $c nice -n 19 sh -c "while :; do :; done" & done; '
echo "host_load_1min=$(uptime | sed -E 's/.*load averages?: *//' | awk '{print $1}')" >&2

case "$kind" in
  hypha)
    docker run --rm --name hypha-playground-jitter-hypha --cpuset-cpus 2,3,4,5 --shm-size 1g \
      -v hypha-playground-sdk:/sdk:ro -v "$root:/repo:ro" -v "$work:/work" \
      -e HYPHA_DOMAIN=jitter -e JITTER_SECONDS="$seconds" -e JITTER_OUT="$out" "$builder" \
      bash -c "$spin cat /proc/loadavg >&2; ${JITTER_PRELOAD:+LD_PRELOAD=/work/epoll_trace.so EPOLL_TRACE_OUT=/work/epoll-$rate.csv} taskset -c 2,3 /work/bare_cycle /repo/compare/jitter/rate$rate.toml" ;;
  sleep)
    docker run --rm --name hypha-playground-jitter-sleep --cpuset-cpus 2,3,4,5 \
      -v "$work:/work" "$builder" \
      bash -c "$spin cat /proc/loadavg >&2; taskset -c 2,3 /work/sleep_loop $rate $seconds $out" ;;
  ros)
    docker run --rm --name hypha-playground-jitter-ros --cpuset-cpus 2,3,4,5 \
      -v "$root:/repo:ro" -v "$work:/work" hypha-playground-ros:robot_localization \
      bash -c "source /opt/ros/noetic/setup.bash; taskset -c 4,5 /repo/compare/ros/start-master.sh; $spin cat /proc/loadavg >&2; taskset -c 2,3 /work/ros_timer $rate $seconds $out" ;;
  *) echo "usage: run.sh <hypha|sleep|ros> <rate_hz> [seconds]" >&2; exit 2 ;;
esac
