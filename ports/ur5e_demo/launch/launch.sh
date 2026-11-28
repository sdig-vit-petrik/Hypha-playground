#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# The UR5e demo under hypha launch (launch/ur5e_demo.toml): builds nothing, so build the two ports first:
#   scripts/build.sh ur5e_demo && scripts/build.sh robot_state_publisher
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
export PATH="$root/build/ur5e_demo:$root/build/robot_state_publisher:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

export UR5E_DEMO_DIR=$(cd -- "$here/.." && pwd -P)
cd "$UR5E_DEMO_DIR"
exec hypha launch "${1:-up}" launch/ur5e_demo.toml "${@:2}"
