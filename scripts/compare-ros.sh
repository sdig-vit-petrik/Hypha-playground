#!/usr/bin/env bash
# usage: compare-ros.sh <port>
#
# Runs the original ROS 1 node and the ported Hypha node of <port> under the same input, one at
# a time, each in a Linux container, and writes reports/compare/<port>.md. The port's side of
# the comparison is compare/<port>/ (port.env, params.toml, the input generator and the probes,
# and a report.py if the port needs its own report).
#
# Needs Docker, the Hypha checkout at HYPHA_CHECKOUT (default <repo>/../Hypha; read only) and the
# Hypha builder image of its commit (docker/build.sh builder). Images and volumes it keeps:
#   hypha-playground-ros:<port>   ros:noetic with the released ros-noetic package of the port
#   hypha-playground-sdk          the Hypha SDK of HYPHA_COMMIT, built from source, and the port
#
# Environment: COMPARE_NODE_CPUS (default 2,3) and COMPARE_PROBE_CPUS (default 4,5) are the
# Docker VM CPUs of the node and of the probe; each container gets both sets. HYPHA_CHECKOUT.
set -euo pipefail

if [ "$#" -ne 1 ]; then
  echo "usage: compare-ros.sh <port>" >&2
  exit 2
fi

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
port="$1"
port_dir="$root/compare/$port"
if [ ! -f "$port_dir/port.env" ]; then
  echo "compare-ros.sh: no comparison for '$port' (expected $port_dir/port.env)" >&2
  exit 2
fi
PHASES=(paced full)
# shellcheck source=/dev/null
. "$port_dir/port.env"

checkout="${HYPHA_CHECKOUT:-$root/../Hypha}"
commit="${HYPHA_COMMIT:-$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")}"
node_cpus="${COMPARE_NODE_CPUS:-2,3}"
probe_cpus="${COMPARE_PROBE_CPUS:-4,5}"
work="$root/build/compare/$port"
sdk_volume=hypha-playground-sdk
ros_image="hypha-playground-ros:$port"
shm_size=1g

builder_tag="$(git -C "$checkout" rev-parse --short=12 "$commit:docker")-$(uname -m | sed 's/x86_64/amd64/;s/aarch64/arm64/')"
builder="ghcr.io/sdig-vit-petrik/hypha-builder:$builder_tag"
if ! docker image inspect "$builder" > /dev/null 2>&1; then
  echo "compare-ros.sh: no image $builder; build it in $checkout with docker/build.sh builder" >&2
  exit 1
fi

log() { echo "compare-ros: $*" >&2; }

# The first 1 minute load average of this host, as `uptime` prints it.
host_load() { uptime | sed -E 's/.*load averages?: *//' | awk '{print $1}' | tr , .; }

in_builder() { docker run --rm -v "$root:/repo:ro" -v "$work:/work" "$builder" "$@"; }

# run_side <side> <phase> <image> <docker options...> -- <NAME=value of run_side.sh...>
# One container: <side> is ros or hypha, <phase> paced (the functional run), paced-repeat (the
# same, again) or full (the performance run); a phase of a port may be any other name, which
# replays the paced input, and one that starts with "lockstep" runs on simulated time (SIM_TIME
# of run_side.sh). The raw results are left in $work/<side>-<phase>.
run_side() {
  local side="$1" phase="$2" image="$3" options=() env=() input=paced rate="$PACED_RATE_HZ"
  shift 3
  while [ "$1" != "--" ]; do options+=("$1"); shift; done
  shift
  [ "$phase" = full ] && { input=full; rate="$RATE_HZ"; }
  [[ "$phase" == lockstep* ]] && env+=(-e SIM_TIME=1)
  for assignment in "$@" "RUN=$side-$phase" "INPUT=/work/input-$input.csv" "RATE_HZ=$rate" \
      "DURATION_S=$DURATION_S" "NODE_CPUS=$node_cpus" "PROBE_CPUS=$probe_cpus"; do
    env+=(-e "$assignment")
  done
  echo "$side-${phase}_host_load=$(host_load)" >> "$work/meta.env"
  docker run --rm --name "hypha-playground-run-$side" --cpuset-cpus "$node_cpus,$probe_cpus" \
    -v "$root:/repo:ro" -v "$work:/work" ${options[@]+"${options[@]}"} "${env[@]}" \
    "$image" /repo/compare/run_side.sh
}

mkdir -p "$work"
: > "$work/meta.env"

log "input: seed $SEED, $DURATION_S s at $PACED_RATE_HZ Hz (paced) and $RATE_HZ Hz (full)"
in_builder sh -c "python3 /repo/compare/$port/generate_input.py $SEED $PACED_RATE_HZ $DURATION_S > /work/input-paced.csv"
in_builder sh -c "python3 /repo/compare/$port/generate_input.py $SEED $RATE_HZ $DURATION_S > /work/input-full.csv"
ros_args="$(in_builder python3 /repo/compare/ros_args.py "/repo/compare/$port/params.toml" \
  "/repo/ports/$port/${HYPHA_NODE_CONFIG}")"

if ! docker image inspect "$ros_image" > /dev/null 2>&1; then
  log "building $ros_image"
  docker build --build-arg "ROS_PACKAGE=$ROS_PACKAGE" -t "$ros_image" "$root/compare/ros"
fi

if ! docker run --rm -v "$sdk_volume:/sdk:ro" "$builder" test -e "/sdk/$commit/done"; then
  log "building the Hypha SDK $commit into volume $sdk_volume (first run only)"
  docker volume create "$sdk_volume" > /dev/null
  git -C "$checkout" archive "$commit" | docker run -i --rm -v "$sdk_volume:/sdk" "$builder" \
    sh -c "mkdir -p /sdk/$commit/src && tar -x -C /sdk/$commit/src"
  docker run --rm -v "$sdk_volume:/sdk" -v "$root:/repo:ro" "$builder" \
    /repo/compare/hypha/build-sdk.sh "$commit"
fi
log "building the port and its probe"
docker run --rm -e CMAKE_BUILD_TYPE=Release -v "$sdk_volume:/sdk" -v "$root:/repo:ro" "$builder" \
  /repo/compare/hypha/build-port.sh "$commit" "$port"

{
  echo "port=$port"
  echo "date=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "host=$(uname -srm)"
  echo "docker=$(docker info --format '{{.OperatingSystem}}, {{.NCPU}} CPUs, {{.MemTotal}} bytes, {{.Architecture}}')"
  echo "node_cpus=$node_cpus"
  echo "probe_cpus=$probe_cpus"
  echo "seed=$SEED"
  echo "paced_rate_hz=$PACED_RATE_HZ"
  echo "rate_hz=$RATE_HZ"
  echo "duration_s=$DURATION_S"
  echo "ros_image=$(docker image inspect --format '{{.Id}}' "$ros_image")"
  echo "ros_version=$(docker run --rm "$ros_image" dpkg-query -W -f '${Package} ${Version}' "ros-noetic-$(echo "$ROS_PACKAGE" | tr _ -)")"
  echo "hypha_commit=$commit"
  echo "builder_image=$builder"
  for quaternion in ${QUATERNIONS[@]+"${QUATERNIONS[@]}"}; do echo "quaternion=$quaternion"; done
} >> "$work/meta.env"

ros_node="$ROS_NODE_EXE __name:=$ROS_NODE_NAME $(echo "$ros_args" | tr '\n' ' ')"
hypha_sdk="/sdk/$commit"
hypha_node="$hypha_sdk/playground/build/$port/$HYPHA_NODE_EXE /repo/ports/$port/$HYPHA_NODE_CONFIG"
{
  echo "ros_node=$ros_node"
  echo "hypha_node=$hypha_node"
} >> "$work/meta.env"

# The paced run feeds the functional comparison at a rate no node should lose a sample at;
# the full run is the performance measurement (and a second functional comparison, as run).
# A port may list more in PHASES (port.env), such as paced-repeat: the paced run again.
for phase in "${PHASES[@]}"; do
  log "measuring the ROS 1 node ($phase)"
  run_side ros "$phase" "$ros_image" -- "NODE_CMD=$ros_node" \
    "PROBE_CMD=python3 /repo/compare/$port/ros_probe.py" \
    "MASTER_CMD=/repo/compare/ros/start-master.sh"
  log "measuring the Hypha node ($phase)"
  run_side hypha "$phase" "$builder" --shm-size "$shm_size" -v "$sdk_volume:/sdk:ro" -- \
    "NODE_CMD=$hypha_node" "PROBE_CMD=$hypha_sdk/probe-$port/hypha_probe" "HYPHA_DOMAIN=compare"
done

log "writing reports/compare/$port.md"
report=/repo/compare/report.py
if [ -f "$port_dir/report.py" ]; then report="/repo/compare/$port/report.py"; fi
in_builder python3 "$report" /work "/repo/compare/$port/params.toml" > "$work/report.md"
mkdir -p "$root/reports/compare"
cp "$work/report.md" "$root/reports/compare/$port.md"
log "done"
