#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# The UR5e system under hypha launch (launch/arm6dof.toml). It builds nothing: `./build.sh arm6dof` builds the ports
# it runs (systems/arm6dof/ports).
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
path=""
for port in $(cat "$here/../ports"); do
  path="$path:$root/build/$port"
done
export PATH="${path#:}:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

# a bus domain of its own: another system on this machine (a second /clock driver) is not this one
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-arm6dof}"

export ARM6DOF_DIR=$(cd -- "$here/.." && pwd -P)
cd "$ARM6DOF_DIR"
exec hypha launch "${1:-up}" launch/arm6dof.toml "${@:2}"
