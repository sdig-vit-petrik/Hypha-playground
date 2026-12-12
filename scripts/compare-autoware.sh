#!/usr/bin/env bash
# usage: compare-autoware.sh [runs=6]
#        compare-autoware.sh --order [runs=6]      prints the layout order of each round and exits (nothing is built or run)
#
# The resource comparison of the Autoware stack on ROS 2 (composable and multiprocess) and on Hypha: `runs` rounds of the three runs, interleaved, each in a
# fresh container of its own (compare/autoware/run_stack.sh inside it). The order of the layouts in a round is one of the six permutations of the three, in the order
# hypha composable multiprocess / hypha multiprocess composable / composable hypha multiprocess / composable multiprocess hypha / multiprocess hypha composable /
# multiprocess composable hypha, round after round (round 7 starts over): a run leaves the VM warm and loaded, and a fixed order would give every layout the same
# position and the same predecessor. With a multiple of 6 rounds every layout stands in every position twice and, within a round, follows each of the other two twice
# (the first run of a round follows the last of the round before, which the design does not balance). Builds both sides first (the Hypha SDK
# volume and the twelve nodes, the ROS 2 image), makes the XYZIRC bag and the parameter files for ROS 2 if they are not there, and writes
#
#   build/compare/autoware/<UTC time>/meta.env             what ran on what (images, commits, bags and their sha256, the host, Docker, the resources)
#   build/compare/autoware/<UTC time>/runs.tsv             one line per run: layout, round, attempt, position in the round, directory, exit code, nr_throttled,
#                                                          the two load gates, cache_dropped, valid, why (the reasons the script saw, `-` when none)
#   build/compare/autoware/<UTC time>/<layout>-<n>/        samples.jsonl snapshots.jsonl pids.txt events.env exit_code host_load.txt outputs[.mcap] node-logs/ ...
#
# <layout> is hypha, composable or multiprocess. A run is invalid when its exit code is not 0, nr_throttled is above 0, the page cache was not dropped, the
# container held a process nobody measured (unlisted.txt), a ros2 daemon ran (daemon_at_end), the stack was not ready (ready=0) or, on ROS 2, a parameter did not
# reach its node (params_check=failed); and for every reason that the report derives from the run alone (`report.py --check-run`: empty_output, dropped_input, missing, gone,
# outputs, ...); only the count validity of the outputs, which compares all runs, is left for the report. An invalid run is run once more into <layout>-<n>-retry, and both
# stay; if the retry is invalid too, it is recorded and the series goes on (the report lists both). A directory is never reused: every run, and
# every series, has a new name (a Docker bind mount of a directory that was deleted and made again shows the old one).
#
# The containers (the same on every side): --cpuset-cpus 2-9 (the stack on 2-7, the player, the recorder and the sampler on 8,9, by taskset inside),
# no CPU quota, --memory 6g with no swap (--memory-swap 6g), --shm-size 2g, a tmpfs at /tmp/iceoryx2. The ROS 2 containers also set the three sysctl that
# Autoware's Cyclone DDS settings ask for.
#
# Fast cores (HOLD_FAST_CORES, default 1 on macOS, else 0; #113): on a quiet Apple-silicon Mac the host runs the short, periodic bursts of the VM on its efficiency cores,
# which adds CPU seconds, and more to the lighter stack. During every run (a retry too) one detached container (pgcmp-<series>-<run>-hold, the same pinned alpine) runs one
# busy loop on each vCPU of the VM that is outside the cpuset of the stack's container (VM CPUs 0..N-1 minus the cpuset: `0,1` for 10 vCPUs and 2-9), which keeps the
# host on its performance cores (the stand-in for Linux's `performance` governor). It starts after the load gates, the cache drop and the sockstat baseline (that one is VM-wide
# and must not see the loops) and is removed right after the run's `docker run` returns, and by the EXIT, INT and TERM trap. With no vCPU outside the cpuset the hold is off and
# the log says so. meta.env: hold_fast_cores=0|1, hold_cpus; host_load.txt of a run: hold=on|off.
#
# Before every run the page cache of the container VM is dropped (drop_caches.txt in the run's directory; a privileged alpine container, pinned by digest,
# writes /proc/sys/vm/drop_caches).
#
# Two load gates, both before every run (host_load.txt of the run): the 1 minute load average of the host (macOS: `sysctl -n vm.loadavg`) must be below LOAD_LIMIT
# (3.0), and the 1 minute load average of the container VM itself (/proc/loadavg, read by a throwaway container) below VM_LOAD_LIMIT (2.0): the VM's load is
# what the run before it left behind. Each waits up to LOAD_WAIT_S (600) and VM_LOAD_WAIT_S (default LOAD_WAIT_S) seconds and then runs anyway, recording
# gate=timeout / vm_gate=timeout, and the run is flagged. The VM's load 1/5/15 at the gate is recorded (vm_load1, vm_load5, vm_load15).
#
# Environment: HOLD_FAST_CORES (0 or 1), HYPHA_CHECKOUT (default <repo>/../Hypha; read only), HYPHA_COMMIT (default the file HYPHA_COMMIT), ISUZU_INPUT (the mcap of Hypha),
# ISUZU_DB3 (the rosbag2 bag of ROS 2), LAYOUTS (default "hypha composable multiprocess": the order of the first round), LOAD_LIMIT, LOAD_WAIT_S,
# VM_LOAD_LIMIT, VM_LOAD_WAIT_S, SETTLE_S, READY_TIMEOUT and TAIL_S (see run_stack.sh), COMPARE_STACK_CPUS (2-7), COMPARE_PLAYER_CPUS (8,9), CMAKE_BUILD_PARALLEL_LEVEL, MAKEFLAGS, COLCON_WORKERS.
set -euo pipefail

# round_layouts <round> <layouts>: the layouts of a round: the permutation number (round - 1) mod n! of the layouts as given, permutations in lexicographic order of
# the positions in the list (for hypha composable multiprocess: HCM, HMC, CHM, CMH, MHC, MCH). Works for any number of layouts (the factorial number system).
round_layouts() {
  local n="$1" k i j d f idx out=""
  local -a items rest
  read -ra items <<< "$2"
  k="${#items[@]}"
  f=1
  for ((i = 2; i <= k; i++)); do f=$((f * i)); done
  idx=$(((n - 1) % f))
  for ((i = 0; i < k; i++)); do
    f=1
    for ((j = 2; j <= k - 1 - i; j++)); do f=$((f * j)); done
    d=$((idx / f))
    idx=$((idx % f))
    out="$out${out:+ }${items[d]}"
    rest=()
    for ((j = 0; j < ${#items[@]}; j++)); do [ "$j" -ne "$d" ] && rest+=("${items[j]}"); done
    items=(${rest[@]+"${rest[@]}"})
  done
  echo "$out"
}

if [ "${1:-}" = --order ]; then
  rounds="${2:-6}"
  case "$rounds" in ''|*[!0-9]*|0) echo "usage: compare-autoware.sh --order [rounds=6]" >&2; exit 2 ;; esac
  for n in $(seq 1 "$rounds"); do echo "round $n: $(round_layouts "$n" "${LAYOUTS:-hypha composable multiprocess}")"; done
  exit 0
fi

runs="${1:-6}"
case "$runs" in ''|*[!0-9]*|0) echo "usage: compare-autoware.sh [runs=6]" >&2; exit 2 ;; esac

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
checkout="${HYPHA_CHECKOUT:-$root/../Hypha}"
commit="${HYPHA_COMMIT:-$(tr -d '[:space:]' < "$root/HYPHA_COMMIT")}"
mcap="${ISUZU_INPUT:-$checkout/data/isuzu/all-sensors-bag1/isuzu-localization-bag1.mcap}"
db3="${ISUZU_DB3:-$checkout/data/isuzu/all-sensors-bag1/all-sensors-bag1.db3}"
layouts="${LAYOUTS:-hypha composable multiprocess}"
load_limit="${LOAD_LIMIT:-3.0}"
load_wait="${LOAD_WAIT_S:-600}"
vm_load_limit="${VM_LOAD_LIMIT:-2.0}"
vm_load_wait="${VM_LOAD_WAIT_S:-$load_wait}"
tail_s="${TAIL_S:-3}"
# the throwaway containers that read the VM's load and drop its page cache: alpine, pinned by digest (the index digest of alpine:latest of 2026-12-11)
alpine="alpine@sha256:f59abe656b692d901e184be3445e084786602108599d2a51d229c0f5a48c71bf"
stack_cpus="${COMPARE_STACK_CPUS:-2-7}"
player_cpus="${COMPARE_PLAYER_CPUS:-8,9}"
cpuset="2-9"
case "$stack_cpus,$player_cpus" in 2-7,8,9) ;; *) cpuset="$stack_cpus,$player_cpus" ;; esac
memory=6g
shm=2g
if [ "$(uname -s)" = Darwin ]; then hold_default=1; else hold_default=0; fi
hold_fast_cores="${HOLD_FAST_CORES:-$hold_default}"
case "$hold_fast_cores" in 0|1) ;; *) echo "HOLD_FAST_CORES is 0 or 1" >&2; exit 2 ;; esac
series_root="$root/build/compare/autoware"
series="$series_root/$(date -u +%Y%m%dT%H%M%SZ)"

log() { echo "compare-autoware: $*" >&2; }

# cpu_list <list>: the CPUs of a cpuset list ("2-7,8,9"), one per line
cpu_list() {
  local part
  for part in ${1//,/ }; do
    case "$part" in
      *-*) seq "${part%-*}" "${part#*-}" ;;
      *) echo "$part" ;;
    esac
  done
}

# hold_cpus_of <vm cpu count> <cpuset>: the vCPUs 0..count-1 that are not in the cpuset, as a comma separated list (empty when there is none)
hold_cpus_of() {
  local count="$1" taken free="" i
  taken=" $(cpu_list "$2" | tr '\n' ' ') "
  for ((i = 0; i < count; i++)); do
    case "$taken" in *" $i "*) ;; *) free="$free${free:+,}$i" ;; esac
  done
  echo "$free"
}

# the container that holds the host's performance cores (see the header); empty when none runs. Removed by the trap whatever happens.
hold_name=""
hold_stop() {
  if [ -n "$hold_name" ]; then docker rm -f "$hold_name" > /dev/null 2>&1 || true; fi
  hold_name=""
}
trap hold_stop EXIT
trap 'hold_stop; exit 130' INT
trap 'hold_stop; exit 143' TERM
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
hold_cpus=""
if [ "$hold_fast_cores" = 1 ]; then
  vm_cpus="$(docker info --format '{{.NCPU}}')"
  case "$vm_cpus" in ''|*[!0-9]*) vm_cpus=0 ;; esac
  hold_cpus="$(hold_cpus_of "$vm_cpus" "$cpuset")"
  if [ -z "$hold_cpus" ]; then
    log "no fast-core hold: the VM has $vm_cpus vCPU(s) and the cpuset $cpuset takes all of them, so no vCPU is left for the busy loops"
    hold_fast_cores=0
  else
    log "fast-core hold: busy loops on vCPU(s) $hold_cpus of the VM (outside the cpuset $cpuset) during every run"
  fi
fi
python3 "$root/compare/autoware/params.py" "$root/systems/autoware/config" "$series/params" > /dev/null

# ------------------------------------------------------------------ meta
sha() { shasum -a 256 "$1" | cut -d' ' -f1; }
# toolchain <side> <image>: `toolchain_<side>_<what>=<version>` of the compiler and the libraries the nodes of that side are built with and run on (the same
# probe on both images: the compiler, and the version of the Debian package of each library, or `not installed`)
toolchain() {
  docker run --rm --entrypoint sh "$2" -c '
    echo "gcc=$(gcc --version 2>&1 | head -n 1)"
    echo "os=$(. /etc/os-release && echo "$PRETTY_NAME")"
    for p in libpcl-dev libeigen3-dev libc6 libstdc++6 ros-humble-rclcpp ros-humble-cyclonedds; do
      echo "$p=$(dpkg-query -W -f="\${Version}" "$p" 2> /dev/null || echo "not installed")"
    done' 2> /dev/null | sed "s/^/toolchain_$1_/" || true
}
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
  echo "tail_s=$tail_s"
  echo "load_limit=$load_limit"
  echo "load_wait_s=$load_wait"
  echo "vm_load_limit=$vm_load_limit"
  echo "vm_load_wait_s=$vm_load_wait"
  echo "alpine_image=$alpine"
  echo "hold_fast_cores=$hold_fast_cores"
  echo "hold_cpus=$hold_cpus"
  echo "layout_order=the six permutations of the layouts in turn (round 7 starts over), from: $layouts"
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
  toolchain hypha "$builder"
  toolchain ros2 "$ros_image"
} > "$series/meta.env"
printf 'layout\tround\tattempt\tposition\tdir\texit_code\tnr_throttled\tload_gate\tvm_gate\tcache_dropped\tvalid\twhy\n' > "$series/runs.tsv"

# ------------------------------------------------------------------ one run
# host_loadavg: "<1 min> <5 min> <15 min>" of the host; host_load: the 1 minute one
host_loadavg() {
  if command -v sysctl > /dev/null && sysctl -n vm.loadavg > /dev/null 2>&1; then sysctl -n vm.loadavg | tr -d '{}' | awk '{print $1, $2, $3}'; else cut -d' ' -f1-3 /proc/loadavg; fi
}
host_load() { host_loadavg | cut -d' ' -f1; }

# gate <file>: waits for the load, writes the file, sets $gate (ok or timeout)
gate_on_load() {
  local started now load l5 l15
  started="$(date +%s)"
  while :; do
    read -r load l5 l15 <<< "$(host_loadavg)"
    now="$(date +%s)"
    if awk -v l="$load" -v m="$load_limit" 'BEGIN{exit !(l<m)}'; then gate=ok; break; fi
    if [ $((now - started)) -ge "$load_wait" ]; then gate=timeout; break; fi
    sleep 10
  done
  printf 'load1=%s\nload5=%s\nload15=%s\nwaited_s=%s\nlimit=%s\ngate=%s\ntime=%s\n' "$load" "$l5" "$l15" "$((now - started))" "$load_limit" "$gate" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$1"
}

# vm_loadavg: "<1 min> <5 min> <15 min>" of the container VM (a throwaway container reads the VM's /proc/loadavg), empty when docker fails
vm_loadavg() {
  docker run --rm "$alpine" cat /proc/loadavg 2> /dev/null | awk 'NF >= 3 {print $1, $2, $3}'
}

# vm_gate_on_load <file>: the same wait for the VM's own load (the run before leaves it high; the host gate cannot see that). Appends vm_load1, vm_load5,
# vm_load15, vm_waited_s and vm_gate (ok, timeout, or unknown when the load cannot be read) to the file, and sets $vm_gate
vm_gate_on_load() {
  local started now load="" l1
  started="$(date +%s)"
  while :; do
    load="$(vm_loadavg)"
    now="$(date +%s)"
    l1="${load%% *}"
    if [ -z "$load" ]; then vm_gate=unknown; break; fi
    if awk -v l="$l1" -v m="$vm_load_limit" 'BEGIN{exit !(l<m)}'; then vm_gate=ok; break; fi
    if [ $((now - started)) -ge "$vm_load_wait" ]; then vm_gate=timeout; break; fi
    sleep 5
  done
  read -r l1 l5 l15 <<< "${load:-}"
  printf 'vm_load1=%s\nvm_load5=%s\nvm_load15=%s\nvm_limit=%s\nvm_waited_s=%s\nvm_gate=%s\n' "${l1:-}" "${l5:-}" "${l15:-}" "$vm_load_limit" "$((now - started))" "$vm_gate" >> "$1"
}

# drop_caches <file>: the page cache of the container VM, so that no run is charged for (or spared) the bag that the run before it read: cgroup v2 charges a
# cached page to the cgroup that touched it first. Sets $dropped (yes or no).
drop_caches() {
  { echo "before:"; docker run --rm --privileged "$alpine" sh -c 'sync; grep -E "^(MemFree|Cached)" /proc/meminfo; echo 3 > /proc/sys/vm/drop_caches && echo "after:" && grep -E "^(MemFree|Cached)" /proc/meminfo'; } > "$1" 2>&1 \
    && dropped=yes || dropped=no
  echo "cache_dropped=$dropped" >> "$1"
}

# sockstat_baseline <file>: /proc/net/sockstat as a fresh container sees it BEFORE the container of the run starts: the TCP and UDP `mem` are the kernel's protocol-wide
# counters (every container of the VM is in them), so what the VM held at that moment is the baseline of the run's socket-buffer figure
sockstat_baseline() {
  docker run --rm "$alpine" cat /proc/net/sockstat > "$1" 2> /dev/null || : > "$1"
}

# hold_start <run name> <file>: starts the container that keeps one busy loop on each hold vCPU and appends hold=on|off to the file; sets $hold_name while it runs. A hold
# that cannot start is off (and logged): the run goes ahead, the file says so.
hold_start() {
  local count
  hold_name=""
  if [ "$hold_fast_cores" = 1 ]; then
    count="$(cpu_list "$hold_cpus" | wc -l | tr -d ' ')"
    if docker run -d --rm --name "pgcmp-$(basename "$series")-$1-hold" --cpuset-cpus "$hold_cpus" "$alpine" \
         sh -c 'n=$1; while [ "$n" -gt 0 ]; do (while :; do :; done) & n=$((n - 1)); done; wait' sh "$count" > /dev/null 2>&1; then
      hold_name="pgcmp-$(basename "$series")-$1-hold"
    else
      log "$1: the fast-core hold did not start: the run goes ahead without it (hold=off)"
    fi
  fi
  echo "hold=$([ -n "$hold_name" ] && echo on || echo off)" >> "$2"
}

# run_one <layout> <dir name>: the exit code of the container in $rc
run_one() {
  local layout="$1" name="$2" dir="$series/$2"
  local opts=(--rm --name "pgcmp-$(basename "$series")-$name" --cpuset-cpus "$cpuset" --memory "$memory" --memory-swap "$memory" --shm-size "$shm"
              --tmpfs /tmp/iceoryx2 -v "$root:/repo:ro" -v "$dir:/out" -e "STACK_CPUS=$stack_cpus" -e "PLAYER_CPUS=$player_cpus"
              -e "SETTLE_S=${SETTLE_S:-5}" -e "READY_TIMEOUT=${READY_TIMEOUT:-20}" -e "TAIL_S=$tail_s")
  mkdir -p "$dir"
  gate_on_load "$dir/host_load.txt"
  vm_gate_on_load "$dir/host_load.txt"
  drop_caches "$dir/drop_caches.txt"
  sockstat_baseline "$dir/sockstat_baseline.txt"
  hold_start "$name" "$dir/host_load.txt"
  case "$layout" in
    hypha)
      docker run "${opts[@]}" -e "SDK=/sdk/$commit" -e BAG=/bag/input.mcap -v hypha-playground-sdk:/sdk:ro -v "$mcap:/bag/input.mcap:ro" \
        "$builder" /repo/compare/autoware/run_stack.sh hypha /out > "$dir/runner.log" 2>&1 && rc=0 || rc=$? ;;
    composable|multiprocess)
      docker run "${opts[@]}" --sysctl net.core.rmem_max=2147483647 --sysctl net.ipv4.ipfrag_time=3 --sysctl net.ipv4.ipfrag_high_thresh=134217728 \
        -e BAG=/bag -e PARAMS=/params -v "$xyzirc:/bag:ro" -v "$series/params:/params:ro" \
        "$ros_image" /repo/compare/autoware/run_stack.sh "$layout" /out > "$dir/runner.log" 2>&1 && rc=0 || rc=$? ;;
    *) hold_stop; log "unknown layout $layout"; exit 2 ;;
  esac
  hold_stop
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

# check_run <layout> <dir name>: the codes (one per line) of the reasons that report.py derives from this run alone: empty_output, dropped_input, missing, gone, outputs, and
# also those that the script sees itself, and `check_failed` when report.py crashed (exit other than 0 or 3). Not `count`: the counts are compared over all runs. The reasons with their text are kept in check_run.txt of the run.
check_run() {
  local out status=0 dir="$series/$2"
  out="$(python3 "$root/compare/autoware/report.py" --check-run "$series" "$2" "$1" 2> "$dir/check_run.err")" || status=$?
  # exit 0: no reason; 3: reasons (on stdout); anything else (2 usage or a crash, 1 an uncaught exception, 127 no python) means the run was not checked, which is a reason of its own
  if [ "$status" != 0 ] && [ "$status" != 3 ]; then
    log "$2: report.py --check-run failed (exit $status, check_run.err): the run is not checked, so it counts as invalid (check_failed)"
    out="check_failed	report.py --check-run exited $status (check_run.err)"
  fi
  printf '%s\n' "$out" > "$dir/check_run.txt"
  printf '%s\n' "$out" | cut -f1
}

# record <layout> <round> <attempt> <position> <dir name>: one line of runs.tsv; succeeds when the run is valid. The reasons are the ones that the script sees itself and
# those that the report derives from the run alone (check_run); the counts of the outputs are the report's, over all runs
record() {
  local nr valid=yes dir="$series/$5" why="" code
  nr="$(throttled "$dir")"
  [ "$rc" != 0 ] && why="$why,exit_code"
  [ "$nr" != 0 ] && why="$why,throttled"
  [ "$dropped" = no ] && why="$why,cache"
  [ -s "$dir/unlisted.txt" ] && why="$why,unlisted"
  grep -q '^daemon_at_end=' "$dir/events.env" 2> /dev/null && why="$why,daemon_at_end"
  grep -q '^ready=0$' "$dir/events.env" 2> /dev/null && why="$why,not_ready"
  grep -q '^params_check=failed$' "$dir/events.env" 2> /dev/null && why="$why,params"
  for code in $(check_run "$1" "$5"); do
    case ",$why," in *",$code,"*) ;; *) why="$why,$code" ;; esac
  done
  [ -n "$why" ] && valid=no
  why="${why#,}"
  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$1" "$2" "$3" "$4" "$5" "$rc" "$nr" "$gate" "$vm_gate" "$dropped" "$valid" "${why:--}" >> "$series/runs.tsv"
  log "$5: exit $rc, nr_throttled $nr, load gate $gate, vm gate $vm_gate -> valid=$valid (${why:--})"
  [ "$valid" = yes ]
}

rc=0
gate=ok
vm_gate=ok
dropped=no
for n in $(seq 1 "$runs"); do
  position=0
  for layout in $(round_layouts "$n" "$layouts"); do
    position=$((position + 1))
    log "round $n/$runs, position $position: $layout"
    run_one "$layout" "$layout-$n"
    if ! record "$layout" "$n" 1 "$position" "$layout-$n"; then
      log "invalid: once more"
      run_one "$layout" "$layout-$n-retry"
      record "$layout" "$n" 2 "$position" "$layout-$n-retry" || true
    fi
  done
done
log "done: $series (runs.tsv)"
echo "$series"
