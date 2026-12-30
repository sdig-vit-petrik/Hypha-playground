#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | whole [--attach] | attach | down]
# Four aircraft and one load under hypha launch: up with the MPC (launch/slung_load.toml), whole with one controller of the whole machine
# (launch/slung_load_whole.toml). It builds nothing:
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
command=${1:-up}
units=launch/slung_load.toml
if [ "$command" = whole ]; then
  command=up
  units=launch/slung_load_whole.toml
  whole_designs config/vehicle.toml data/loop_free_plan.csv data/back_free_plan.csv
fi
# one name for both: they share the clock and the port of Foxglove, so only one of them can be up
exec hypha launch "$command" "$units" --session slung_load "${@:2}"
