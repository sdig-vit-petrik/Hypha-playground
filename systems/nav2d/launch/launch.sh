#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# The 2D navigation stack under hypha launch (launch/nav2d.toml). It builds nothing: build the ports it runs and
# the system's own nodes first:
#   for p in nav2d_sim robot_state_publisher robot_localization map_server amcl move_base twist_mux \
#            safety_watchdog diagnostic_aggregator; do scripts/build.sh $p; done
#   cmake -S systems/nav2d -B build/nav2d -DCMAKE_PREFIX_PATH=.sdk && cmake --build build/nav2d --target nav2d_mission nav2d_map
# On a machine that cannot build map_server (macOS: no SDL_image 1.2) the stand-in nav2d_map is run in its place.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
path="$root/build/nav2d/app"
for port in nav2d_sim robot_state_publisher robot_localization map_server amcl move_base twist_mux safety_watchdog diagnostic_aggregator; do
  path="$path:$root/build/$port"
done
export PATH="$path:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

# a bus domain of its own: another system on this machine (a second /clock driver) is not this one
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-nav2d}"

# the mission of a demo goes on (config/nav2d_mission_demo.toml); record.sh sets the one that ends
export NAV2D_MISSION_CONFIG="${NAV2D_MISSION_CONFIG:-config/nav2d_mission_demo.toml}"

export NAV2D_DIR=$(cd -- "$here/.." && pwd -P)
if ! command -v map_server > /dev/null 2>&1; then
  echo "launch.sh: no map_server built: running the stand-in nav2d_map" >&2
  export NAV2D_MAP_EXE=nav2d_map NAV2D_MAP_CONFIG=config/nav2d_map.toml
fi
cd "$NAV2D_DIR"
exec hypha launch "${1:-up}" launch/nav2d.toml "${@:2}"
