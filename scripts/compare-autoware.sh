#!/usr/bin/env bash
# usage: compare-autoware.sh [runs=5]
#
# The resource comparison of the Autoware stack on ROS 2 (composable and multiprocess) and on Hypha: `runs` rounds of the three runs, interleaved
# hypha, composable, multiprocess, each in a fresh container of its own (compare/autoware/run_stack.sh inside it). Builds both sides first (the Hypha SDK
# volume and the twelve nodes, the ROS 2 image), makes the XYZIRC bag and the parameter files for ROS 2 if they are not there, and writes
#
#   build/compare/autoware/<UTC time>/meta.env             what ran on what (images, commits, bags and their sha256, the host, Docker, the resources)
#   build/compare/autoware/<UTC time>/runs.tsv             one line per run: layout, round, attempt, directory, exit code, nr_throttled, valid
#   build/compare/autoware/<UTC time>/<layout>-<n>/        samples.jsonl snapshots.jsonl pids.txt events.env exit_code host_load.txt outputs[.mcap] node-logs/ ...
#
# <layout> is hypha, composable or multiprocess. A run is invalid when its exit code is not 0 or nr_throttled is above 0 (the count validity of the
# outputs is for the report); an invalid run is run once more into <layout>-<n>-retry, and both stay. A directory is never reused: every run, and
# every series, has a new name (a Docker bind mount of a directory that was deleted and made again shows the old one).
#
# The containers (the same on every side): --cpuset-cpus 2-9 (the stack on 2-7, the player, the recorder and the sampler on 8,9, by taskset inside),
# no CPU quota, --memory 6g with no swap (--memory-swap 6g), --shm-size 2g, a tmpfs at /tmp/iceoryx2. The ROS 2 containers also set the three sysctl that
# Autoware's Cyclone DDS settings ask for.
#
# Before every run the page cache of the container VM is dropped (drop_caches.txt in the run's directory; a privileged alpine container writes /proc/sys/vm/drop_caches).
#
# The host load gate: before each run the 1 minute load average of the host (macOS: `sysctl -n vm.loadavg`) must be below LOAD_LIMIT (3.0); it waits up to
# LOAD_WAIT_S (600) s and then runs anyway, recording gate=timeout in the run's host_load.txt and runs.tsv.
#
# Environment: HYPHA_CHECKOUT (default <repo>/../Hypha; read only), HYPHA_COMMIT (default the file HYPHA_COMMIT), ISUZU_INPUT (the mcap of Hypha),
# ISUZU_DB3 (the rosbag2 bag of ROS 2), LAYOUTS (default "hypha composable multiprocess": the order of a round), LOAD_LIMIT, LOAD_WAIT_S,
# SETTLE_S and READY_TIMEOUT (see run_stack.sh), COMPARE_STACK_CPUS (2-7), COMPARE_PLAYER_CPUS (8,9), CMAKE_BUILD_PARALLEL_LEVEL, MAKEFLAGS, COLCON_WORKERS.
set -euo pipefail

runs="${1:-5}"
case "$runs" in ''|*[!0-9]*|0) echo "usage: compare-autoware.sh [runs=5]" >&2; exit 2 ;; esac

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
checkout="${HYPHA_CHECKOUT:-$root/../Hypha}"
commit="${HYPHA_COMMIT:-$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")}"
mcap="${ISUZU_INPUT:-$checkout/data/isuzu/all-sensors-bag1/isuzu-localization-bag1.mcap}"
db3="${ISUZU_DB3:-$checkout/data/isuzu/all-sensors-bag1/all-sensors-bag1.db3}"
layouts="${LAYOUTS:-hypha composable multiprocess}"
load_limit="${LOAD_LIMIT:-3.0}"
load_wait="${LOAD_WAIT_S:-600}"
stack_cpus="${COMPARE_STACK_CPUS:-2-7}"
player_cpus="${COMPARE_PLAYER_CPUS:-8,9}"
cpuset="2-9"
case "$stack_cpus,$player_cpus" in 2-7,8,9) ;; *) cpuset="$stack_cpus,$player_cpus" ;; esac
memory=6g
shm=2g
series_root="$root/build/compare/autoware"
series="$series_root/$(date -u +%Y%m%dT%H%M%SZ)"

log() { echo "compare-autoware: $*" >&2; }
[ -f "$mcap" ] && [ -f "$db3" ] || { log "no $mcap or $db3 (HYPHA_CHECKOUT, ISUZU_INPUT, ISUZU_DB3)"; exit 2; }

# ------------------------------------------------------------------ both sides, built
log "the Hypha SDK $commit and the twelve nodes"
read -r builder _ < <(HYPHA_CHECKOUT="$checkout" HYPHA_COMMIT="$commit" "$root/compare/autoware/hypha/sdk.sh")
docker run --rm -e CMAKE_BUILD_TYPE=Release -e CMAKE_BUILD_PARALLEL_LEVEL -e CCACHE_DIR=/sdk/ccache -e CCACHE_BASEDIR=/sdk -e CCACHE_MAXSIZE=5G \
  -v hypha-playground-sdk:/sdk -v "$root:/repo:ro" "$builder" /repo/compare/autoware/hypha/build.sh "$commit" >&2
log "the ROS 2 image"
ros_image="$("$root/compare/autoware/build-ros2.sh")"

# ------------------------------------------------------------------ the inputs of ROS 2 (the XYZIRC bag, kept by the hash of its maker and its source; the parameter files, per series)
mkdir -p "$series_root/inputs"
xyzirc_key="$(printf '%s %s %s\n' "$(shasum -a 256 < "$root/compare/autoware/ros2/xyzirc_bag.py")" "$(stat -f %z "$db3" 2>/dev/null || stat -c %s "$db3")" "$ros_image" | shasum -a 256 | cut -c1-12)"
xyzirc="$series_root/inputs/xyzirc-$xyzirc_key"
if [ ! -f "$xyzirc/metadata.yaml" ]; then
  log "the XYZIRC bag for ROS 2 -> $xyzirc"
  rm -rf "$xyzirc.tmp"
  docker run --rm -v "$root:/repo:ro" -v "$(dirname "$db3"):/bag:ro" -v "$series_root/inputs:/out" "$ros_image" bash -c \
    "source /opt/ros/humble/setup.bash && source /opt/autoware/install/setup.bash && python3 /repo/compare/autoware/ros2/xyzirc_bag.py /bag/$(basename "$db3") /out/xyzirc-$xyzirc_key.tmp" >&2
  mv "$xyzirc.tmp" "$xyzirc"
fi
mkdir -p "$series"
python3 "$root/compare/autoware/params.py" "$root/systems/autoware/config" "$series/params" > /dev/null

# ------------------------------------------------------------------ meta
sha() { shasum -a 256 "$1" | cut -d' ' -f1; }
{
  echo "date=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "runs=$runs"
  echo "layouts=$layouts"
  echo "repo_commit=$(git -C "$root" rev-parse HEAD)"
  echo "repo_dirty=$(git -C "$root" status --porcelain --untracked-files=no | wc -l | tr -d ' ')"
  echo "hypha_commit=$commit"
  echo "hypha_commit_file=$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")"
  echo "hypha_builder_image=$builder"
  echo "hypha_builder_image_id=$(docker image inspect --format '{{.Id}}' "$builder")"
  echo "ros2_image=$ros_image"
  echo "ros2_image_id=$(docker image inspect --format '{{.Id}}' "$ros_image")"
  echo "host_uname=$(uname -srm)"
  echo "host_model=$(sysctl -n hw.model 2>/dev/null || echo unknown)"
  echo "host_cpu=$(sysctl -n machdep.cpu.brand_string 2>/dev/null || echo unknown)"
  echo "host_cpus=$(sysctl -n hw.ncpu 2>/dev/null || nproc)"
  echo "host_memory_bytes=$(sysctl -n hw.memsize 2>/dev/null || echo unknown)"
  echo "host_os=$(sw_vers -productName 2>/dev/null) $(sw_vers -productVersion 2>/dev/null)"
  echo "docker=$(docker info --format '{{.ServerVersion}}, {{.OperatingSystem}}, {{.NCPU}} CPUs, {{.MemTotal}} bytes, {{.Architecture}}, {{.KernelVersion}}')"
  echo "container_runtime=$(docker info --format '{{.OperatingSystem}}') (docker $(docker info --format '{{.ServerVersion}}'), runtime $(docker info --format '{{.DefaultRuntime}}'))"
  echo "container_vm_kernel=$(docker info --format '{{.KernelVersion}}')"
  echo "page_cache=dropped in the container VM before every run (drop_caches.txt of the run)"
  echo "docker_cpus=$(docker info --format '{{.NCPU}}')"
  echo "docker_memory_bytes=$(docker info --format '{{.MemTotal}}')"
  echo "docker_arch=$(docker info --format '{{.Architecture}}')"
  echo "container_cpuset=$cpuset"
  echo "stack_cpus=$stack_cpus"
  echo "player_cpus=$player_cpus"
  echo "container_memory=$memory (memory-swap $memory)"
  echo "container_shm_size=$shm"
  echo "container_cpu_quota=none"
  echo "clock_hz=100"
  echo "settle_s=${SETTLE_S:-5}"
  echo "ready_timeout_s=${READY_TIMEOUT:-20}"
  echo "load_limit=$load_limit"
  echo "load_wait_s=$load_wait"
  echo "bag_hypha=$mcap"
  echo "bag_hypha_bytes=$(stat -f %z "$mcap" 2>/dev/null || stat -c %s "$mcap")"
  echo "bag_hypha_sha256=$(sha "$mcap")"
  echo "bag_ros2_source=$db3"
  echo "bag_ros2_source_bytes=$(stat -f %z "$db3" 2>/dev/null || stat -c %s "$db3")"
  echo "bag_ros2_source_sha256=$(sha "$db3")"
  echo "bag_ros2_xyzirc=$xyzirc"
  echo "bag_ros2_xyzirc_bytes=$(stat -f %z "$xyzirc"/*.db3 2>/dev/null || stat -c %s "$xyzirc"/*.db3)"
  echo "bag_ros2_xyzirc_sha256=$(sha "$xyzirc"/*.db3)"
  docker run --rm -e "SDK=/sdk/$commit" -v hypha-playground-sdk:/sdk:ro -v "$root:/repo:ro" "$builder" /repo/compare/autoware/hypha/hashes.sh
} > "$series/meta.env"
printf 'layout\tround\tattempt\tdir\texit_code\tnr_throttled\tload_gate\tcache_dropped\tvalid\n' > "$series/runs.tsv"

# ------------------------------------------------------------------ one run
host_load() {
  if command -v sysctl > /dev/null && sysctl -n vm.loadavg > /dev/null 2>&1; then sysctl -n vm.loadavg | tr -d '{}' | awk '{print $1}'; else cut -d' ' -f1 /proc/loadavg; fi
}

# gate <file>: waits for the load, writes the file, sets $gate (ok or timeout)
gate_on_load() {
  local started now load
  started="$(date +%s)"
  while :; do
    load="$(host_load)"
    now="$(date +%s)"
    if awk -v l="$load" -v m="$load_limit" 'BEGIN{exit !(l<m)}'; then gate=ok; break; fi
    if [ $((now - started)) -ge "$load_wait" ]; then gate=timeout; break; fi
    sleep 10
  done
  printf 'load1=%s\nwaited_s=%s\nlimit=%s\ngate=%s\ntime=%s\n' "$load" "$((now - started))" "$load_limit" "$gate" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$1"
}

# drop_caches <file>: the page cache of the container VM, so that no run is charged for (or spared) the bag that the run before it read: cgroup v2 charges a
# cached page to the cgroup that touched it first. Sets $dropped (yes or no).
drop_caches() {
  { echo "before:"; docker run --rm --privileged alpine sh -c 'sync; grep -E "^(MemFree|Cached)" /proc/meminfo; echo 3 > /proc/sys/vm/drop_caches && echo "after:" && grep -E "^(MemFree|Cached)" /proc/meminfo'; } > "$1" 2>&1 \
    && dropped=yes || dropped=no
  echo "cache_dropped=$dropped" >> "$1"
}

# run_one <layout> <dir name>: the exit code of the container in $rc
run_one() {
  local layout="$1" name="$2" dir="$series/$2"
  local opts=(--rm --name "pgcmp-$(basename "$series")-$name" --cpuset-cpus "$cpuset" --memory "$memory" --memory-swap "$memory" --shm-size "$shm"
              --tmpfs /tmp/iceoryx2 -v "$root:/repo:ro" -v "$dir:/out" -e "STACK_CPUS=$stack_cpus" -e "PLAYER_CPUS=$player_cpus"
              -e "SETTLE_S=${SETTLE_S:-5}" -e "READY_TIMEOUT=${READY_TIMEOUT:-20}")
  mkdir -p "$dir"
  gate_on_load "$dir/host_load.txt"
  drop_caches "$dir/drop_caches.txt"
  case "$layout" in
    hypha)
      docker run "${opts[@]}" -e "SDK=/sdk/$commit" -e BAG=/bag/input.mcap -v hypha-playground-sdk:/sdk:ro -v "$mcap:/bag/input.mcap:ro" \
        "$builder" /repo/compare/autoware/run_stack.sh hypha /out > "$dir/runner.log" 2>&1 && rc=0 || rc=$? ;;
    composable|multiprocess)
      docker run "${opts[@]}" --sysctl net.core.rmem_max=2147483647 --sysctl net.ipv4.ipfrag_time=3 --sysctl net.ipv4.ipfrag_high_thresh=134217728 \
        -e BAG=/bag -e PARAMS=/params -v "$xyzirc:/bag:ro" -v "$series/params:/params:ro" \
        "$ros_image" /repo/compare/autoware/run_stack.sh "$layout" /out > "$dir/runner.log" 2>&1 && rc=0 || rc=$? ;;
    *) log "unknown layout $layout"; exit 2 ;;
  esac
  echo "$rc" > "$dir/exit_code"
  echo "load1_after=$(host_load)" >> "$dir/host_load.txt"
}

# throttled <dir>: the largest nr_throttled of the samples, -1 when there are none
throttled() {
  python3 - "$1/samples.jsonl" <<'PY'
import json, sys
best = -1
try:
    for line in open(sys.argv[1]):
        value = json.loads(line)["container"].get("nr_throttled")
        if value is not None:
            best = max(best, value)
except (OSError, ValueError):
    pass
print(best)
PY
}

record() {  # layout round attempt dirname
  local nr valid=yes
  nr="$(throttled "$series/$4")"
  { [ "$rc" != 0 ] || [ "$nr" != 0 ]; } && valid=no
  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$1" "$2" "$3" "$4" "$rc" "$nr" "$gate" "$dropped" "$valid" >> "$series/runs.tsv"
  log "$4: exit $rc, nr_throttled $nr, load gate $gate -> valid=$valid"
  [ "$valid" = yes ]
}

rc=0
gate=ok
dropped=no
for n in $(seq 1 "$runs"); do
  for layout in $layouts; do
    log "round $n/$runs: $layout"
    run_one "$layout" "$layout-$n"
    if ! record "$layout" "$n" 1 "$layout-$n"; then
      log "invalid: once more"
      run_one "$layout" "$layout-$n-retry"
      record "$layout" "$n" 2 "$layout-$n-retry" || true
    fi
  done
done
log "done: $series (runs.tsv)"
echo "$series"
