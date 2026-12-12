#!/usr/bin/env bash
# usage: sdk.sh   (on the host)
#
# Makes sure the Hypha SDK of HYPHA_COMMIT is in the volume hypha-playground-sdk (built from source in the builder container, first run only), as
# scripts/in-container.sh and scripts/compare-ros.sh do. Prints the builder image and the commit on stdout, `<image> <commit>`.
# Environment: HYPHA_CHECKOUT (default <repo>/../Hypha; read only), HYPHA_COMMIT (default the file HYPHA_COMMIT).
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
checkout="${HYPHA_CHECKOUT:-$root/../Hypha}"
commit="${HYPHA_COMMIT:-$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")}"
sdk_volume=hypha-playground-sdk
builder="$(HYPHA_CHECKOUT="$checkout" HYPHA_COMMIT="$commit" "$root/scripts/builder-image.sh")"

if ! docker run --rm -v "$sdk_volume:/sdk:ro" "$builder" test -e "/sdk/$commit/done"; then
  echo "sdk.sh: building the Hypha SDK $commit into volume $sdk_volume (first run only)" >&2
  docker volume create "$sdk_volume" > /dev/null
  git -C "$checkout" archive "$commit" | docker run -i --rm -v "$sdk_volume:/sdk" "$builder" \
    sh -c "mkdir -p /sdk/$commit/src && tar -x -C /sdk/$commit/src"
  docker run --rm -e CCACHE_DIR=/sdk/ccache -e CCACHE_BASEDIR=/sdk -v "$sdk_volume:/sdk" -v "$root:/repo:ro" "$builder" \
    /repo/compare/hypha/build-sdk.sh "$commit" >&2
fi
echo "$builder $commit"
