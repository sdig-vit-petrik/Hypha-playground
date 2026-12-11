#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# The 2D navigation stack under hypha launch (launch/nav2d.toml). It builds nothing: `./build.sh nav2d` builds the
# ports it runs (systems/nav2d/ports) and the system's own nodes.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
path="$root/build/nav2d/app"
for port in $(cat "$here/../ports"); do
  path="$path:$root/build/$port"
done
export PATH="$path:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

# a bus domain of its own: another system on this machine (a second /clock driver) is not this one
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-nav2d}"

# the mission of a demo goes on (config/nav2d_mission_demo.toml); record.sh sets the one that ends
export NAV2D_MISSION_CONFIG="${NAV2D_MISSION_CONFIG:-config/nav2d_mission_demo.toml}"

export NAV2D_DIR=$(cd -- "$here/.." && pwd -P)
cd "$NAV2D_DIR"
exec hypha launch "${1:-up}" launch/nav2d.toml "${@:2}"
