#!/usr/bin/env bash
# usage: in-container.sh <port> [command...]
#
# Builds the Hypha SDK of HYPHA_COMMIT into the Docker volume hypha-playground-sdk (first run
# only; /sdk/<commit>/done marks it), builds ports/<port> against it there (compare/hypha/
# build-port.sh), and runs <command> in the builder container with a 2 GB /dev/shm and a
# writable /tmp/iceoryx2. In the command, $SDK is /sdk/<commit>, $PORT_BUILD the port's build
# directory (the port's tests write there) and /work (build/in-container/<port> on the host) a
# writable directory; /repo is the repository, read only.
#
# The image is the playground's builder image (scripts/builder-image.sh: Hypha's builder with the
# ports' shared libraries); for a port with a Dockerfile (FROM ARG BUILDER, adding its own system
# libraries), the image that file builds on it; or $IN_CONTAINER_IMAGE.
# Environment: HYPHA_CHECKOUT (default <repo>/../Hypha; read only), HYPHA_SDK_DIR (a host directory
# in place of the volume), CCACHE_MAXSIZE (default 5G), CMAKE_BUILD_TYPE, CMAKE_BUILD_PARALLEL_LEVEL (the jobs
# of the build; by default scripts/build-jobs.sh: the CPUs, at most one per 2 GB of memory).
set -euo pipefail

if [ "$#" -lt 1 ]; then
  echo "usage: in-container.sh <port> [command...]" >&2
  exit 2
fi

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
port="$1"
shift
checkout="${HYPHA_CHECKOUT:-$root/../Hypha}"
commit="$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")"
# a Docker volume, or the host directory HYPHA_SDK_DIR (CI keeps that one in its cache)
sdk_volume="${HYPHA_SDK_DIR:-hypha-playground-sdk}"
work="$root/build/in-container/$port"

builder="$(HYPHA_CHECKOUT="$checkout" HYPHA_COMMIT="$commit" "$root/scripts/builder-image.sh")"
image="${IN_CONTAINER_IMAGE:-$builder}"
if [ -z "${IN_CONTAINER_IMAGE:-}" ] && [ -f "$root/ports/$port/Dockerfile" ]; then
  image="hypha-playground-port:$port"
  docker build -q --build-arg "BUILDER=$builder" -t "$image" "$root/ports/$port" > /dev/null
fi

if ! docker run --rm -v "$sdk_volume:/sdk:ro" "$builder" test -e "/sdk/$commit/done"; then
  echo "in-container: building the Hypha SDK $commit into volume $sdk_volume (first run only)" >&2
  if [ -n "${HYPHA_SDK_DIR:-}" ]; then mkdir -p "$HYPHA_SDK_DIR"; else docker volume create "$sdk_volume" > /dev/null; fi
  git -C "$checkout" archive "$commit" | docker run -i --rm -v "$sdk_volume:/sdk" "$builder" \
    sh -c "mkdir -p /sdk/$commit/src && tar -x -C /sdk/$commit/src"
  docker run --rm -v "$sdk_volume:/sdk" -v "$root:/repo:ro" "$builder" \
    /repo/compare/hypha/build-sdk.sh "$commit"
fi

# ccache keeps its files beside the SDKs, so a rebuild of an unchanged unit is a copy.
# A publisher reserves the slots of its subscribers in /dev/shm: those of a cloud do not fit Docker's 64 MB
docker run --rm --shm-size 2g -e CMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" -e CMAKE_BUILD_PARALLEL_LEVEL \
  -e CCACHE_DIR=/sdk/ccache -e CCACHE_BASEDIR=/sdk -e CCACHE_MAXSIZE="${CCACHE_MAXSIZE:-5G}" \
  -v "$sdk_volume:/sdk" \
  -v "$root:/repo:ro" "$image" /repo/compare/hypha/build-port.sh "$commit" "$port"

if [ "$#" -gt 0 ]; then
  mkdir -p "$work"
  docker run --rm --shm-size 2g --tmpfs /tmp/iceoryx2 -e "SDK=/sdk/$commit" \
    -e "PORT_BUILD=/sdk/$commit/playground/build/$port" -v "$sdk_volume:/sdk" \
    -v "$root:/repo:ro" -v "$work:/work" "$image" "$@"
fi
