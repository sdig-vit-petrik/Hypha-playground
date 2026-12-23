#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# Three aircraft, a net and a kid under hypha launch (launch/play_catch.toml). It builds nothing:
#   cmake -S systems/play_catch -B build/play_catch -DCMAKE_PREFIX_PATH=<prefix> && cmake --build build/play_catch
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
export PATH="$root/build/play_catch:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

# a bus domain of its own: another system on this machine (a second /clock driver) is not this one
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-play_catch}"
# the open loop, for every node: the simulator runs at its own pace and waits for none of them
export HYPHA_OPEN_LOOP=1

export PLAY_CATCH_DIR=$(cd -- "$here/.." && pwd -P)
cd "$PLAY_CATCH_DIR"
exec hypha launch "${1:-up}" launch/play_catch.toml "${@:2}"
