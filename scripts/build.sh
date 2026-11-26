#!/usr/bin/env bash
# usage: build.sh <port>
#
# Configures ports/<port> into build/<port> against the installed Hypha SDK
# (HYPHA_PREFIX, default <repo>/.sdk), builds it and runs its tests with ctest.
set -euo pipefail

if [ "$#" -ne 1 ]; then
  echo "usage: build.sh <port>" >&2
  exit 2
fi

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
port="$1"
source_dir="$root/ports/$port"
build_dir="$root/build/$port"
prefix="${HYPHA_PREFIX:-$root/.sdk}"

if [ ! -f "$source_dir/CMakeLists.txt" ]; then
  echo "build.sh: no port '$port' (expected $source_dir/CMakeLists.txt)" >&2
  exit 2
fi

cmake -S "$source_dir" -B "$build_dir" -DCMAKE_PREFIX_PATH="$prefix" \
  -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
cmake --build "$build_dir" --parallel
ctest --test-dir "$build_dir" --output-on-failure
