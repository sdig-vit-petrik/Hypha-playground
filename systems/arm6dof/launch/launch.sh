#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# The UR5e system under hypha launch (launch/arm6dof.toml). It builds nothing: build the ports it runs first:
#   for p in ur5e_demo robot_state_publisher safety_watchdog diagnostic_aggregator; do scripts/build.sh $p; done
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
path=""
for port in ur5e_demo robot_state_publisher safety_watchdog diagnostic_aggregator; do
  path="$path:$root/build/$port"
done
export PATH="${path#:}:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

# a bus domain of its own: another system on this machine (a second /clock driver) is not this one
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-arm6dof}"

export ARM6DOF_DIR=$(cd -- "$here/.." && pwd -P)
cd "$ARM6DOF_DIR"
exec hypha launch "${1:-up}" launch/arm6dof.toml "${@:2}"
