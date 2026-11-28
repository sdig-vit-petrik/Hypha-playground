#!/usr/bin/env bash
# usage: test-all.sh [port...]
#
# Builds and tests every port and system (or the ones named) in the Hypha builder container with
# in-container.sh, after fetching the vendor SDKs. Keeps going past a failed port and exits
# non-zero when any failed. In GitHub Actions each port is a collapsible log group.
set -uo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
"$root/scripts/fetch-vendor.sh" || exit 1

if [ "$#" -eq 0 ]; then
  for dir in "$root"/ports/*/ "$root"/systems/*/; do [ -d "$dir" ] && set -- "$@" "$(basename "$dir")"; done
fi

failed=()
for port in "$@"; do
  [ -n "${GITHUB_ACTIONS:-}" ] && echo "::group::$port"
  "$root/scripts/in-container.sh" "$port" || failed+=("$port")
  [ -n "${GITHUB_ACTIONS:-}" ] && echo "::endgroup::"
done

echo "test-all.sh: $(($# - ${#failed[@]}))/$# ports and systems passed"
if [ "${#failed[@]}" -gt 0 ]; then
  printf 'failed: %s\n' "${failed[@]}" >&2
  exit 1
fi
