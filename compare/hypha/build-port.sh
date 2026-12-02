#!/usr/bin/env bash
# usage (inside the Hypha builder container): build-port.sh <commit> <port|system>
#
# Builds ports/<port> (or systems/<system>, with every port: it builds the libraries of several) and the probe of compare/<port> against the SDK installed by
# build-sdk.sh. The repository is mounted read-only at /repo, so the port is built from a copy
# of scripts/ and ports/ in /sdk/<commit>/playground (cp -a keeps the time stamps, so an
# unchanged file does not rebuild) by that copy's scripts/build.sh, with HYPHA_PREFIX set. A
# copy of .upstream/<port> (a port that builds a vendor library from it) is made too. A port
# with no compare/<port>/hypha_probe.cpp (see scripts/in-container.sh) gets no probe.
set -euo pipefail

sdk="/sdk/$1"
port="$2"
playground="$sdk/playground"

mkdir -p "$playground/ports"
cp -a /repo/scripts "$playground/"
# every port, not only this one: a port may build a sibling's source (the bus test of safety_watchdog compiles
# twist_mux), and a system builds the libraries of several; cp -a keeps the time stamps, so an unchanged file does
# not rebuild
cp -a /repo/ports/. "$playground/ports/"
if [ -d "/repo/systems/$port" ] && [ ! -d "/repo/ports/$port" ]; then
  mkdir -p "$playground/systems"
  cp -a "/repo/systems/$port" "$playground/systems/"
fi
# The upstream clone of a port that builds a vendor library from it (no git data), at the same
# relative place as in the repository.
if [ -d "/repo/.upstream/$port" ]; then
  mkdir -p "$playground/.upstream"
  tar -C /repo/.upstream --exclude=.git -cf - "$port" | tar -C "$playground/.upstream" -xf -
fi
HYPHA_PREFIX="$sdk/prefix" "$playground/scripts/build.sh" "$port"

[ -f "/repo/compare/$port/hypha_probe.cpp" ] || exit 0
cmake -S /repo/compare/hypha -B "$sdk/probe-$port" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$sdk/prefix" -DPROBE_SOURCE="/repo/compare/$port/hypha_probe.cpp"
cmake --build "$sdk/probe-$port" --parallel "$(/repo/scripts/build-jobs.sh)"
