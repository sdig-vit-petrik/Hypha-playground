#!/usr/bin/env bash
# usage: build-jobs.sh
#
# Prints how many compile jobs a build runs: CMAKE_BUILD_PARALLEL_LEVEL when set, else the CPUs,
# at most one job per 2 GB of memory (a PCL or Boost unit of the autoware ports takes about
# 1.5 GB). The build scripts pass it to `cmake --build --parallel`, which without a number runs
# `make -j` with no limit: the autoware system then compiles every port at once and runs the
# machine out of memory.
set -euo pipefail

if [ -n "${CMAKE_BUILD_PARALLEL_LEVEL:-}" ]; then
  echo "$CMAKE_BUILD_PARALLEL_LEVEL"
  exit 0
fi

if [ -r /proc/meminfo ]; then
  cpus="$(nproc)"
  memory_kb="$(awk '/^MemTotal:/ {print $2}' /proc/meminfo)"
else
  cpus="$(sysctl -n hw.ncpu)"
  memory_kb="$(($(sysctl -n hw.memsize) / 1024))"
fi
by_memory="$((memory_kb / (2 * 1024 * 1024)))"
jobs="$((cpus < by_memory ? cpus : by_memory))"
echo "$((jobs > 0 ? jobs : 1))"
