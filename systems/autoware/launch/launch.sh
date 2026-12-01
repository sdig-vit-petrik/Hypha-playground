#!/usr/bin/env bash
# Usage: launch.sh [up [--attach] | attach | down]
# The Autoware stack of the ports on an Isuzu bag under hypha launch (launch/autoware.toml). It builds nothing: `./build.sh autoware`
# builds the ports it runs (systems/autoware/ports) and the system's own node.
# The cameras need the weights of the detector (scripts/fetch-vendor.sh puts yolox_tiny.onnx in .upstream/autoware_yolox/).
# ISUZU_INPUT is the bag that is played (default: the slice of fixtures/, the tests' fixture, 0.5 s of clouds and of the cameras before 6 s of GNSS and IMU;
# the 18 s of all-sensors bag 4 with the GSOF records, `isuzu-localization.mcap` of the Isuzu data, has the whole route: play it to
# watch the stack). ISUZU_RATE is the speed (default 1);
# ISUZU_LOOP= (empty) plays the bag once, otherwise it loops; ISUZU_DELAY the seconds before the bag starts (default 4: 30 gives time to connect Foxglove at ws://localhost:8768, layout: launch/foxglove_layout.json).
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$here/../../..
path="$root/build/autoware/app"
for port in $(cat "$here/../ports"); do
  path="$path:$root/build/$port"
done
export PATH="$path:${HYPHA_PREFIX:-$root/.sdk}/bin:$PATH"

# a bus domain of its own: another system on this machine is not this one
export HYPHA_DOMAIN="${HYPHA_DOMAIN:-autoware}"

export AUTOWARE_DIR=$(cd -- "$here/.." && pwd -P)
# the bag plays in a loop (ISUZU_LOOP=: once)
export ISUZU_LOOP="${ISUZU_LOOP-1}"
export ISUZU_INPUT="${ISUZU_INPUT:-$AUTOWARE_DIR/fixtures/isuzu_slice.mcap}"
cd "$AUTOWARE_DIR"
exec hypha launch "${1:-up}" launch/autoware.toml --session "${AUTOWARE_SESSION:-autoware}" "${@:2}"
