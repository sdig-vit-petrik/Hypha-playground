#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | flow [--attach] | stroke [--attach] | attach | down | throw [wide]]
# flow is up with the network as the planner, stroke with the stroke that is guided.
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

if [ "${1:-}" = throw ]; then  # on the game's clock: the simulator refuses what is sent ahead of it
  [ "${2:-}" = wide ] && wide=true || wide=false
  HYPHA_USE_SIM_TIME=1 exec hypha topic pub /throw "data = $wide"
fi
if [ "${1:-}" = flow ] || [ "${1:-}" = stroke ]; then
  export PLAY_CATCH_PLANNER=catch_planner_$1
  [ "$1" = stroke ] && export PLAY_CATCH_WORLD=world_peg.toml
  set -- up "${@:2}"
fi
exec hypha launch "${1:-up}" launch/play_catch.toml "${@:2}"
