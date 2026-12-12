#!/usr/bin/env bash
# usage (inside the Hypha builder container, /repo mounted read-only, the SDK volume at /sdk): build.sh <commit>
#
# Builds the twelve executables of nodes.txt against the SDK of <commit>, as compare/hypha/build-port.sh stages and builds a port (the same copy of scripts/,
# ports/ and systems/autoware under /sdk/<commit>/playground, the same configure of scripts/build.sh: Release, ccache, the SDK as the prefix, build
# directory playground/build/<port>), but only the target of each node: not the tests of the ports, which scripts/build.sh builds and runs and which
# build-port.sh therefore also does. The executables are left in /sdk/<commit>/playground/build/<port>/ (autoware_isuzu_initializer in .../autoware/app/).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sdk="/sdk/$1"
playground="$sdk/playground"
export CCACHE_DIR="${CCACHE_DIR:-/sdk/ccache}" CCACHE_BASEDIR="${CCACHE_BASEDIR:-/sdk}"

mkdir -p "$playground/ports" "$playground/systems"
cp -a /repo/scripts "$playground/"
cp -a /repo/ports/. "$playground/ports/"
cp -a /repo/systems/autoware "$playground/systems/"
while read -r name; do
  if [ -n "$name" ] && [ -d "/repo/.upstream/$name" ]; then
    mkdir -p "$playground/.upstream"
    tar -C /repo/.upstream --exclude=.git -cf - "$name" | tar -C "$playground/.upstream" -xf -
  fi
done < /repo/systems/autoware/ports

jobs="$(/repo/scripts/build-jobs.sh)"
launcher=()
command -v ccache > /dev/null && launcher=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)

# the project that has the node: ports/<port> (hypha_add_node(<exe> ..., or the foreach of the euclidean cluster), or the system's own (the initializer)
declare -A done_configure
while read -r name executable _config; do
  case "$name" in ''|'#'*) continue ;; esac
  # the whole name, delimited on both sides (a name that is the prefix of another, or is part of a longer item list, is not a match), and exactly one project
  mapfile -t projects < <(grep -lE "(hypha_add_node\(${executable}[[:space:])]|IN ITEMS ([^)]* )?${executable}[ )])" "$playground"/ports/*/CMakeLists.txt "$playground"/systems/autoware/app/CMakeLists.txt || true)
  [ "${#projects[@]}" -gt 0 ] || { echo "build.sh: no hypha_add_node($executable ...) in the ports" >&2; exit 1; }
  [ "${#projects[@]}" -eq 1 ] || { echo "build.sh: $executable is in more than one project: ${projects[*]}" >&2; exit 1; }
  project="${projects[0]}"
  source_dir="$(dirname "$project")"
  [ "$(basename "$source_dir")" = app ] && source_dir="$playground/systems/autoware"
  build_dir="$playground/build/$(basename "$source_dir")"
  if [ -z "${done_configure[$source_dir]:-}" ]; then
    cmake -S "$source_dir" -B "$build_dir" -DCMAKE_PREFIX_PATH="$sdk/prefix" -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" "${launcher[@]}"
    done_configure[$source_dir]=1
  fi
  cmake --build "$build_dir" --parallel "$jobs" --target "$executable"
done < "$here/nodes.txt"
