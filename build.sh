#!/usr/bin/env bash
# usage: ./build.sh [port|system ...]
#
# Builds the named ports and systems natively into build/<name> against the installed SDK
# (HYPHA_PREFIX, default .sdk; scripts/install-hypha.sh puts it there), or every one when none is
# named. A system first builds the ports its launch runs (systems/<system>/ports), so its
# launch/launch.sh runs what was just built. Runs no tests: ./test.sh does. Keeps going past a
# failed build and exits non-zero when any failed.
set -uo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
prefix="${HYPHA_PREFIX:-$root/.sdk}"
jobs="$("$root/scripts/build-jobs.sh")"

if [ "$#" -eq 0 ]; then
  # a port is a directory with a CMakeLists.txt (the message packages and libraries the ports share are built by them)
  for dir in "$root"/ports/*/; do [ -f "$dir/CMakeLists.txt" ] && set -- "$@" "$(basename "$dir")"; done
  for dir in "$root"/systems/*/; do set -- "$@" "$(basename "$dir")"; done
fi

# Each project once, in order: a system's ports before the system.
projects=()
add() {
  case " ${projects[*]-} " in *" $1 "*) return ;; esac
  projects+=("$1")
}
for name in "$@"; do
  if [ ! -f "$root/ports/$name/CMakeLists.txt" ] && [ -f "$root/systems/$name/ports" ]; then
    for port in $(cat "$root/systems/$name/ports"); do add "$port"; done
  fi
  add "$name"
done

built=0
failed=()
for name in "${projects[@]}"; do
  source_dir="$root/ports/$name"
  [ -f "$source_dir/CMakeLists.txt" ] || source_dir="$root/systems/$name"
  if [ ! -f "$source_dir/CMakeLists.txt" ]; then
    # a system of launch files only (arm6dof) has nothing of its own to build
    [ -f "$root/systems/$name/ports" ] && continue
    echo "build.sh: no port or system '$name'" >&2
    failed+=("$name")
    continue
  fi
  echo "== $name"
  if cmake -S "$source_dir" -B "$root/build/$name" -DCMAKE_PREFIX_PATH="$prefix" \
       -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" > /dev/null &&
     cmake --build "$root/build/$name" --parallel "$jobs"; then
    built=$((built + 1))
  else
    failed+=("$name")
  fi
done

echo "build.sh: $built/$((built + ${#failed[@]})) built"
if [ "${#failed[@]}" -gt 0 ]; then
  printf 'failed: %s\n' "${failed[@]}" >&2
  exit 1
fi
