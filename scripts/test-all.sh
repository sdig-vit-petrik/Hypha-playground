#!/usr/bin/env bash
# usage: test-all.sh [port|compare-autoware...]
#
# Builds and tests every port and system (or the ones named) in the Hypha builder container with
# in-container.sh, after fetching the vendor SDKs. Keeps going past a failed port and exits
# non-zero when any failed. In GitHub Actions each port is a collapsible log group.
#
# The unit tests of compare/autoware (Python only, no Docker: the sampler, the parameter translation, the report) and of the soak monitor of
# systems/autoware, which uses that sampler, are a step of their own: they run with no argument, or with the argument `compare-autoware`
# (alone, it skips the ports). They need Python 3.11 or later (tomllib).
set -uo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

run_compare=0
ports=()
for arg in "$@"; do
  if [ "$arg" = compare-autoware ]; then run_compare=1; else ports+=("$arg"); fi
done
if [ "$#" -eq 0 ]; then
  run_compare=1
  # a system of launch files only (arm6dof composes ports) has nothing to build
  for dir in "$root"/ports/*/ "$root"/systems/*/; do [ -f "$dir/CMakeLists.txt" ] && ports+=("$(basename "$dir")"); done
fi
set -- ${ports[@]+"${ports[@]}"}
[ "$#" -gt 0 ] && { "$root/scripts/fetch-vendor.sh" || exit 1; }

failed=()
for port in "$@"; do
  [ -n "${GITHUB_ACTIONS:-}" ] && echo "::group::$port"
  "$root/scripts/in-container.sh" "$port" || failed+=("$port")
  [ -n "${GITHUB_ACTIONS:-}" ] && echo "::endgroup::"
done

if [ "$run_compare" = 1 ]; then
  [ -n "${GITHUB_ACTIONS:-}" ] && echo "::group::compare-autoware"
  if python3 -c 'import sys; sys.exit(sys.version_info < (3, 11))' 2> /dev/null; then
    for tests in compare/autoware systems/autoware/soak/monitor/test; do
      python3 -m unittest discover -s "$root/$tests" -p 'test_*.py' || failed+=(compare-autoware)
    done
  elif [ -n "${GITHUB_ACTIONS:-}" ]; then
    echo "test-all.sh: compare-autoware needs Python 3.11 or later (tomllib): $(python3 --version 2>&1)" >&2
    failed+=(compare-autoware)
  else
    echo "test-all.sh: skipping compare-autoware: it needs Python 3.11 or later (tomllib), not $(python3 --version 2>&1)" >&2
  fi
  [ -n "${GITHUB_ACTIONS:-}" ] && echo "::endgroup::"
fi

port_failures=0
for name in ${failed[@]+"${failed[@]}"}; do [ "$name" != compare-autoware ] && port_failures=$((port_failures + 1)); done
echo "test-all.sh: $(($# - port_failures))/$# ports and systems passed"
if [ "${#failed[@]}" -gt 0 ]; then
  printf 'failed: %s\n' "${failed[@]}" >&2
  exit 1
fi
