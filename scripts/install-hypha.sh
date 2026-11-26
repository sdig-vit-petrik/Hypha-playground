#!/usr/bin/env bash
# usage: install-hypha.sh [hypha checkout, default ../Hypha]
#
# Installs the Hypha SDK and tools from an existing checkout into <repo>/.sdk. Checks out
# nothing: the checkout must already be at the commit in HYPHA_COMMIT.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
checkout="${1:-$root/../Hypha}"
prefix="$root/.sdk"

if [ ! -f "$checkout/install.sh" ] || ! git -C "$checkout" rev-parse --git-dir >/dev/null 2>&1; then
  echo "install-hypha.sh: $checkout is not a Hypha git checkout (no install.sh)" >&2
  exit 2
fi

expected="$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")"
actual="$(git -C "$checkout" rev-parse HEAD)"
if [ "$actual" != "$expected" ]; then
  echo "install-hypha.sh: $checkout is at $actual," >&2
  echo "  but HYPHA_COMMIT is $expected." >&2
  echo "  Check it out first: git -C \"$checkout\" checkout $expected" >&2
  exit 1
fi

bash "$checkout/install.sh" "$prefix"
