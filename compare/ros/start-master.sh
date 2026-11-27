#!/usr/bin/env bash
# Starts roscore in the background and returns when the master answers. With SIM_TIME set, the
# nodes that start after it follow /clock.
set -euo pipefail

roscore &
until rosnode list > /dev/null 2>&1; do
  sleep 0.1
done
[ -z "${SIM_TIME:-}" ] || rosparam set /use_sim_time true
