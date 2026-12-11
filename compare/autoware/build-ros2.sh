#!/usr/bin/env bash
# usage: build-ros2.sh
#
# Builds the image of the ROS 2 side of the Autoware comparison (compare/autoware/ros2/Dockerfile) and prints its tag on stdout:
# hypha-playground-ros2-autoware:<first 12 hex of the hash of autoware.repos, Dockerfile, smoke.sh, src/ and the staged vendor/>. An image of that
# tag that exists is not built again. The build context is staged in a temporary directory: ros2/ and vendor/, the files of
# ports/applanix_driver/src that compare_adapters compiles (gsof_from_ros.{hpp,cpp}), so no copy of them is committed.
#
#   MAKEFLAGS=-j4 COLCON_WORKERS=2   the bound of the build (the defaults); an unbounded make -j has OOMed before
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
here="$root/compare/autoware/ros2"
port="$root/ports/applanix_driver/src"

context="$(mktemp -d)"
trap 'rm -rf "$context"' EXIT
mkdir -p "$context/vendor"
cp -R "$here/Dockerfile" "$here/autoware.repos" "$here/smoke.sh" "$here/src" "$context/"
cp "$port/gsof_from_ros.hpp" "$port/gsof_from_ros.cpp" "$context/vendor/"

hash="$(cd "$context" && find . -type f | LC_ALL=C sort | xargs shasum -a 256 | shasum -a 256 | cut -c1-12)"
tag="hypha-playground-ros2-autoware:$hash"

if docker image inspect "$tag" >/dev/null 2>&1; then
  echo "build-ros2.sh: $tag exists" >&2
else
  docker build --build-arg "MAKEFLAGS=${MAKEFLAGS:--j4}" --build-arg "COLCON_WORKERS=${COLCON_WORKERS:-2}" -t "$tag" "$context" >&2
fi
echo "$tag"
