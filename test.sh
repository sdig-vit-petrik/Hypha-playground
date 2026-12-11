#!/usr/bin/env bash
# usage: ./test.sh [port|system ...]
#
# Builds the named ports and systems with ./build.sh, or every one when none is named, then runs
# their tests natively with ctest: a port's own tests, a system's tests by its label (not those of
# the ports its launch runs). Keeps going past a failure and exits non-zero when any failed. CI runs
# every port in Hypha's builder container instead: scripts/test-all.sh.
set -uo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "$#" -eq 0 ]; then
  # a port is a directory with a CMakeLists.txt (the message packages and libraries the ports share are built by them)
  for dir in "$root"/ports/*/; do [ -f "$dir/CMakeLists.txt" ] && set -- "$@" "$(basename "$dir")"; done
  for dir in "$root"/systems/*/; do set -- "$@" "$(basename "$dir")"; done
fi

"$root/build.sh" "$@"
build_status=$?

tested=0
failed=()
for name in "$@"; do
  if [ -f "$root/ports/$name/CMakeLists.txt" ]; then
    label=()
  elif [ -f "$root/systems/$name/CMakeLists.txt" ]; then
    label=(-L "^${name}\$")
  else
    continue   # a system of launch files only (arm6dof) has no tests; an unknown name failed the build
  fi
  echo "== test $name"
  if ctest --test-dir "$root/build/$name" --output-on-failure --no-tests=error ${label[@]+"${label[@]}"}; then
    tested=$((tested + 1))
  else
    failed+=("$name")
  fi
done

echo "test.sh: $tested/$((tested + ${#failed[@]})) passed"
[ "${#failed[@]}" -eq 0 ] || printf 'failed: %s\n' "${failed[@]}" >&2
[ "$build_status" -eq 0 ] || echo "test.sh: the build failed (above)" >&2
[ "${#failed[@]}" -eq 0 ] && [ "$build_status" -eq 0 ]
