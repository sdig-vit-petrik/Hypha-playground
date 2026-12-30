#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# Four aircraft and one load under hypha launch (launch/slung_load.toml). It builds nothing:
#   cmake -S systems/slung_load -B build/slung_load -DCMAKE_PREFIX_PATH=<prefix> && cmake --build build/slung_load
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
export PATH="$root/build/slung_load:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

# a bus domain of its own: another system on this machine (a second /clock driver) is not this one
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-slung_load}"
# the open loop, for every node: the simulator runs at its own pace and waits for none of them
export HYPHA_OPEN_LOOP=1

export SLUNG_LOAD_DIR=$(cd -- "$here/.." && pwd -P)
cd "$SLUNG_LOAD_DIR"
exec hypha launch "${1:-up}" launch/slung_load.toml "${@:2}"
