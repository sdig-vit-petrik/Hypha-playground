#!/usr/bin/env bash
# usage (inside the Hypha builder container): build-port.sh <commit> <port>
#
# Builds ports/<port> and the probe of compare/<port> against the SDK installed by
# build-sdk.sh. The repository is mounted read-only at /repo, so the port is built from a copy
# of scripts/ and ports/<port> in /sdk/<commit>/playground (cp -a keeps the time stamps, so an
# unchanged file does not rebuild) by that copy's scripts/build.sh, with HYPHA_PREFIX set.
set -euo pipefail

sdk="/sdk/$1"
port="$2"
playground="$sdk/playground"

mkdir -p "$playground/ports"
cp -a /repo/scripts "$playground/"
cp -a "/repo/ports/$port" "$playground/ports/"
HYPHA_PREFIX="$sdk/prefix" "$playground/scripts/build.sh" "$port"

cmake -S /repo/compare/hypha -B "$sdk/probe-$port" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$sdk/prefix" -DPROBE_SOURCE="/repo/compare/$port/hypha_probe.cpp"
cmake --build "$sdk/probe-$port" --parallel
