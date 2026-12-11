#!/usr/bin/env bash
# usage: run.sh [seconds of the bag, default 20]   (on the host)
#
# The Hypha side of the comparison in the builder container: the SDK of HYPHA_COMMIT (sdk.sh, first run only), the twelve nodes of nodes.txt in Release (build.sh),
# then smoke.sh with a 2 GB /dev/shm and a writable /tmp/iceoryx2, as scripts/in-container.sh runs a command. The recording is mounted read only.
# Environment: HYPHA_CHECKOUT (default <repo>/../Hypha; read only), HYPHA_COMMIT, ISUZU_INPUT (default
# <HYPHA_CHECKOUT>/data/isuzu/all-sensors-bag1/isuzu-localization-bag1.mcap), OUT (a host directory for the logs: use a new name for each run; default
# <repo>/build/compare-autoware-hypha/<time>), CMAKE_BUILD_PARALLEL_LEVEL.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
checkout="${HYPHA_CHECKOUT:-$root/../Hypha}"
input="${ISUZU_INPUT:-$checkout/data/isuzu/all-sensors-bag1/isuzu-localization-bag1.mcap}"
out="${OUT:-$root/build/compare-autoware-hypha/$(date +%Y%m%d-%H%M%S)}"
read -r builder commit < <("$root/compare/autoware/hypha/sdk.sh")
mkdir -p "$out"

docker run --rm -e CMAKE_BUILD_TYPE=Release -e CMAKE_BUILD_PARALLEL_LEVEL -e CCACHE_DIR=/sdk/ccache -e CCACHE_BASEDIR=/sdk -e CCACHE_MAXSIZE=5G \
  -v hypha-playground-sdk:/sdk -v "$root:/repo:ro" "$builder" /repo/compare/autoware/hypha/build.sh "$commit"

docker run --rm --shm-size 2g --tmpfs /tmp/iceoryx2 -e "SDK=/sdk/$commit" -e BAG=/bag/input.mcap -e OUT=/out \
  -v hypha-playground-sdk:/sdk:ro -v "$root:/repo:ro" -v "$input:/bag/input.mcap:ro" -v "$out:/out" "$builder" \
  /repo/compare/autoware/hypha/smoke.sh "${1:-20}"
