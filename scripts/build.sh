#!/usr/bin/env bash
# usage: build.sh <port|system>
#
# Configures ports/<port> (or systems/<system>) into build/<name> against the installed Hypha SDK
# (HYPHA_PREFIX, default <repo>/.sdk), builds it and runs its tests with ctest. A system builds the
# libraries of the ports it tests (their own tests are not run): its tests are the ones labelled <system>.
set -euo pipefail

if [ "$#" -ne 1 ]; then
  echo "usage: build.sh <port>" >&2
  exit 2
fi

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
port="$1"
source_dir="$root/ports/$port"
tests=()
if [ ! -f "$source_dir/CMakeLists.txt" ] && [ -f "$root/systems/$port/CMakeLists.txt" ]; then
  source_dir="$root/systems/$port"
  # none with that label is a mistake in its CMakeLists.txt, not a pass
  tests=(-L "^${port}\$" --no-tests=error)
fi
build_dir="$root/build/$port"
prefix="${HYPHA_PREFIX:-$root/.sdk}"

if [ ! -f "$source_dir/CMakeLists.txt" ]; then
  echo "build.sh: no port or system '$port' (expected $source_dir/CMakeLists.txt)" >&2
  exit 2
fi

# through ccache where there is one (the builder image has it)
launcher=()
if command -v ccache > /dev/null; then
  launcher=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi
cmake -S "$source_dir" -B "$build_dir" -DCMAKE_PREFIX_PATH="$prefix" \
  -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" ${launcher[@]+"${launcher[@]}"}
cmake --build "$build_dir" --parallel "$("$root/scripts/build-jobs.sh")"
ctest --test-dir "$build_dir" --output-on-failure ${tests[@]+"${tests[@]}"}
