#!/usr/bin/env bash
# usage (inside the Hypha builder container): build-sdk.sh <commit>
#
# Builds the SDK from /sdk/<commit>/src (the archive of that commit) in /sdk/<commit>/build and
# installs it to /sdk/<commit>/prefix: the cmake commands of Hypha's install.sh, out of tree.
# /sdk/<commit>/done marks a finished install. Cargo downloads its crates into /sdk/cargo.
set -euo pipefail

sdk="/sdk/$1"
export CARGO_HOME=/sdk/cargo
cmake -S "$sdk/src" -B "$sdk/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$sdk/prefix" \
  -DHYPHA_BUILD_TESTS=OFF -DHYPHA_BUILD_EXAMPLES=OFF
cmake --build "$sdk/build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-6}"
cmake --install "$sdk/build"
touch "$sdk/done"
