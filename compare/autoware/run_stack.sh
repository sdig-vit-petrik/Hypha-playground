#!/usr/bin/env bash
# usage (inside the container of a run): run_stack.sh hypha|composable|multiprocess <out dir>
#
# One run of the Autoware comparison, the same steps on both sides:
#   1. the stack starts on STACK_CPUS (default 2-7) and, at once, the recorder of the two output topics on PLAYER_CPUS (default 8,9);
#   2. every node's process is found and written into pids.txt (`<name> <pid> <role> <hosted nodes or ->`), the sampler starts (PLAYER_CPUS);
#   3. READY: every node is seen alive and each output topic is advertised (a publisher) and recorded (the recorder is its subscriber), or READY_TIMEOUT
#      (default 20) seconds after the start of the stack. A node whose process never appears, or is gone, ends the run with 3;
#   4. the player starts on PLAYER_CPUS: the WINDOW is from the start of the player to its exit. Snapshots of every process (snapshots.jsonl)
#      at ready, at the start (just BEFORE the player starts), at the end of the window (the player's exit) and at the tail (TAIL_S later: the stack's
#      work for the last inputs); samples.jsonl once a second from the sampler's start to the end of the window;
#   5. TAIL_S later the recorder and the stack are stopped; what is left is written out (cgroup-*.txt, shm-end.txt, processes-*.txt, events.env).
#      Before that, a node (or the launcher or the recorder) that is gone at the tail ends the run with 3 too.
# ROS 2 only, once, after the tail snapshot (so after the window and the start-up, which it would perturb): compare/autoware/ros2/verify_params.py checks that every parameter
# of the files reached its node (verify_params.txt; events.env params_check=ok|failed). Hypha reads its TOML directly: there is nothing to verify.
# Hypha only: the recorder also records the ~/state of every node (`/<node>/state`, one message a second of the clock), whose `dropped` counters the report reads from
# the last one (the clock stops with the player, so a state is published only while it plays, and `hypha doctor` at the tail finds every node silent).
# Exit: 0 ok; 1 a failure of the runner; 2 usage or a missing input; 3 a node (or the launcher or the recorder) was gone before the end of the window
# or at the tail; 4 the player failed.
#
# hypha:                the twelve nodes of hypha/nodes.txt, each a process (role node), HYPHA_USE_SIM_TIME=1 HYPHA_OPEN_LOOP=1, the player of
#                       hypha/smoke.sh (HYPHA_OPEN_LOOP=1 hypha play --clock --chunk 10 --rate 1), `hypha record`.
#                       Needs SDK=/sdk/<commit> (the built executables), BAG=<isuzu-localization-bag1.mcap>.
# composable|multiprocess: `ros2 launch stack.launch.py layout:=...` (role launcher), the nodes it starts (role node; composable: the one container, named
#                       perception_container here, with the six nodes it hosts in the last column), `ros2 bag play --clock 100 -r 1`, `ros2 bag record`
#                       (sqlite3: the image has no mcap plugin). Needs BAG=<xyzirc bag dir>, PARAMS=<dir of params.py's files>.
# Both need the repository at /repo (read only). The recording of the two outputs: <out>/outputs.mcap (hypha), <out>/outputs/ (ros2: a rosbag2 bag, sqlite3).
layout="${1:?hypha, composable or multiprocess}"
out="${2:?output directory}"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
stack_cpus="${STACK_CPUS:-2-7}"
player_cpus="${PLAYER_CPUS:-8,9}"
ready_s="${READY_TIMEOUT:-20}"
period="${PERIOD:-1}"
cgroup="${CGROUP:-/sys/fs/cgroup}"
tail_s="${TAIL_S:-3}"
settle_s="${SETTLE_S:-5}"

TRACKING=/perception/object_recognition/tracking/objects
KINEMATIC=/localization/kinematic_state
INPUTS=(/tf_static /lvx_client/gsof/ins_solution_49 /lvx_client/gsof/ins_solution_rms_50 /sensing/imu/imu_data /sensing/lidar/concatenated/pointcloud)

case "$layout" in hypha|composable|multiprocess) ;; *) echo "run_stack.sh: layout is hypha, composable or multiprocess" >&2; exit 2 ;; esac
mkdir -p "$out/node-logs"
pids="$out/pids.txt"
events="$out/events.env"
printf '# name pid role hosted-nodes\n' > "$pids"
: > "$events"
: > "$out/snapshots.jsonl"

now() { date +%s.%N; }
event() { echo "$1=$2" >> "$events"; }
add_pid() { echo "$1 $2 $3 ${4:--}" >> "$pids"; }
# alive: the process exists and is not a zombie (a killed child of this shell stays a zombie until waited for)
alive() {
  local rest state
  [ -r "/proc/$1/stat" ] || return 1
  read -r _ rest < "/proc/$1/stat" 2>/dev/null || return 1
  state="${rest##*) }"
  [ "${state:0:1}" != Z ]
}
snapshot() { taskset -c "$player_cpus" python3 "$here/sample.py" --pids "$pids" --cgroup "$cgroup" --once --label "$1" --out "$out/snapshots.jsonl"; }
cgroup_dump() {
  { for f in cpu.stat memory.stat memory.current memory.peak; do echo "== $f"; cat "$cgroup/$f" 2>/dev/null; done; } > "$out/cgroup-$1.txt"
}

mapfile -t node_names < <(awk 'NF && $1 !~ /^#/ {print $1}' "$here/hypha/nodes.txt")
[ "${#node_names[@]}" -eq 12 ] || { echo "run_stack.sh: nodes.txt has ${#node_names[@]} nodes, not 12" >&2; exit 2; }

stack_pids=()      # the processes of the stack, to stop at the end
recorder_pid=""
player_pid=""
sampler_pid=""
launcher_pid=""
status=0

stop_all() {
  # SIGTERM, not SIGINT: a background job of a script has SIGINT ignored; the recorders, ros2 launch and the Hypha nodes all stop and flush on SIGTERM
  [ -n "$recorder_pid" ] && kill -TERM "$recorder_pid" 2>/dev/null
  [ -n "$launcher_pid" ] && kill -TERM "$launcher_pid" 2>/dev/null
  [ "${#stack_pids[@]}" -gt 0 ] && kill -TERM "${stack_pids[@]}" 2>/dev/null
  for _ in $(seq 1 40); do
    local any=0
    for p in $recorder_pid $launcher_pid "${stack_pids[@]}"; do alive "$p" && any=1; done
    [ "$any" = 0 ] && break
    sleep 0.25
  done
  kill -KILL $recorder_pid $player_pid $sampler_pid $launcher_pid "${stack_pids[@]}" 2>/dev/null
  # whatever else is a child (the nodes of ros2 launch)
  pkill -KILL -P "$$" 2>/dev/null
  return 0
}
cleanup() { stop_all; }
trap cleanup EXIT

t_launch="$(now)"
event layout "$layout"
event stack_cpus "$stack_cpus"
event player_cpus "$player_cpus"
event ready_timeout_s "$ready_s"
event tail_s "$tail_s"
event perf_available "$(command -v perf > /dev/null 2>&1 && echo 1 || echo 0)"
event t_launch "$t_launch"

# ---------------------------------------------------------------- start the stack and the recorder
hosts_composed=""
if [ "$layout" = hypha ]; then
  sdk="${SDK:?SDK=/sdk/<commit>}"
  bag="${BAG:-/bag/input.mcap}"
  [ -f "$bag" ] || { echo "run_stack.sh: no bag $bag" >&2; exit 2; }
  build="$sdk/playground/build"
  export PATH="$sdk/prefix/bin:$build/autoware/app:$PATH"
  for dir in "$build"/*/; do PATH="$PATH:${dir%/}"; done
  export HYPHA_DOMAIN="${HYPHA_DOMAIN:-compare_autoware}"
  unset HYPHA_USE_SIM_TIME HYPHA_OPEN_LOOP
  cd "$repo/systems/autoware" || exit 2
  while read -r name executable config; do
    case "$name" in ''|'#'*) continue ;; esac
    command -v "$executable" > /dev/null || { echo "run_stack.sh: no $executable: run compare/autoware/hypha/build.sh" >&2; exit 2; }
    HYPHA_USE_SIM_TIME=1 HYPHA_OPEN_LOOP=1 taskset -c "$stack_cpus" "$executable" "$repo/$config" > "$out/node-logs/$name.log" 2>&1 &
    stack_pids+=("$!")
    add_pid "$name" "$!" node
  done < "$here/hypha/nodes.txt"
  state_topics=()
  for n in "${node_names[@]}"; do state_topics+=("/$n/state"); done
  taskset -c "$player_cpus" hypha record --topics "$TRACKING" "$KINEMATIC" "${state_topics[@]}" -o "$out/outputs.mcap" > "$out/node-logs/recorder.log" 2>&1 &
  recorder_pid=$!
  add_pid recorder "$recorder_pid" recorder
else
  bag="${BAG:-/bag}"
  params="${PARAMS:-/params}"
  [ -d "$bag" ] && [ -d "$params" ] || { echo "run_stack.sh: no bag dir $bag or params dir $params" >&2; exit 2; }
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  # shellcheck disable=SC1091
  source /opt/autoware/install/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="file://$here/ros2/cyclonedds.xml"
  export ROS_LOG_DIR=/tmp/roslog
  mkdir -p "$ROS_LOG_DIR"
  taskset -c "$stack_cpus" ros2 launch "$here/ros2/launch/stack.launch.py" "layout:=$layout" "params:=$params" > "$out/node-logs/launch.log" 2>&1 &
  launcher_pid=$!
  add_pid launcher "$launcher_pid" launcher
  taskset -c "$player_cpus" ros2 bag record -o "$out/outputs" -s sqlite3 "$TRACKING" "$KINEMATIC" > "$out/node-logs/recorder.log" 2>&1 &
  recorder_pid=$!
  add_pid recorder "$recorder_pid" recorder
fi

# ---------------------------------------------------------------- find the processes (ros2: by the name the launch gives them)
if [ "$layout" != hypha ]; then
  if [ "$layout" = composable ]; then
    hosts_composed="$(PYTHONPATH="$here/ros2/launch" python3 -c 'import topics; print(",".join(topics.COMPOSED))')"
    # the localization nodes are processes of their own; the six perception nodes are in the container (autoware_launch's name: pointcloud_container)
    expected=()
    for n in "${node_names[@]}"; do case ",$hosts_composed," in *",$n,"*) ;; *) expected+=("$n") ;; esac; done
    expected+=(pointcloud_container)
  else
    expected=("${node_names[@]}")
  fi
  declare -A found=()
  deadline_find="$(awk -v t="$t_launch" -v s="$ready_s" 'BEGIN{printf "%.3f", t+s}')"
  while :; do
    for n in "${expected[@]}"; do
      [ -n "${found[$n]:-}" ] && continue
      p="$(pgrep -f -- "__node:=$n( |\$)" | head -n 1)"
      if [ -n "$p" ]; then
        found[$n]="$p"
        if [ "$n" = pointcloud_container ]; then add_pid perception_container "$p" node "$hosts_composed"; else add_pid "$n" "$p" node; fi
        stack_pids+=("$p")
      fi
    done
    [ "${#found[@]}" -eq "${#expected[@]}" ] && break
    awk -v d="$deadline_find" -v n="$(now)" 'BEGIN{exit !(n>=d)}' && break
    alive "$launcher_pid" || break
    sleep 0.25
  done
  # a daemon, if one is running, is a helper (nothing here starts one: ready.py has its own probe node, the ros2 bag verbs and `ros2 launch` need none)
  for p in $(pgrep -f -- '_ros2_daemon|ros2-daemon|ros2 daemon' || true); do add_pid ros2_daemon "$p" helper; done
  for n in "${expected[@]}"; do
    [ -n "${found[$n]:-}" ] || { echo "run_stack.sh: no process of node $n" >&2; echo "$n" >> "$out/gone.txt"; status=3; }
  done
fi
event t_pids "$(now)"

# ---------------------------------------------------------------- the sampler
until_file="$out/.until"
rm -f "$until_file"
taskset -c "$player_cpus" python3 "$here/sample.py" --pids "$pids" --cgroup "$cgroup" --period "$period" --out "$out/samples.jsonl" --until "$until_file" \
  > "$out/node-logs/sampler.log" 2>&1 &
sampler_pid=$!
add_pid sampler "$sampler_pid" sampler

# ---------------------------------------------------------------- ready
ready=0
if [ "$status" = 0 ]; then
  deadline="$(awk -v t="$t_launch" -v s="$ready_s" 'BEGIN{printf "%.3f", t+s}')"
  if [ "$layout" = hypha ]; then
    while :; do
      nodes_up="$(hypha node list 2>/dev/null)"
      topics_up="$(hypha topic list -v 2>/dev/null)"
      missing=0
      for n in "${node_names[@]}"; do grep -qE "^alive +$n " <<< "$nodes_up" || missing=1; done
      for t in "$TRACKING" "$KINEMATIC"; do
        line="$(grep -F "$t " <<< "$topics_up" | head -n 1)"
        [[ "$line" =~ [1-9][0-9]*\ publisher ]] && [[ "$line" =~ [1-9][0-9]*\ subscriber ]] || missing=1
      done
      [ "$missing" = 0 ] && { ready=1; break; }
      awk -v d="$deadline" -v n="$(now)" 'BEGIN{exit !(n>=d)}' && break
      sleep 0.2
    done
    echo "ready=$ready" > "$out/ready.txt"
    [ "$ready" = 0 ] && { echo "$nodes_up"; echo "$topics_up" | grep -E "tracking/objects|kinematic_state"; } >> "$out/ready.txt"
  else
    all_nodes="$(IFS=,; echo "${node_names[*]}")"
    [ "$layout" = composable ] && all_nodes="$all_nodes,pointcloud_container"
    if taskset -c "$player_cpus" python3 "$here/ros2/ready.py" --nodes "$all_nodes" --topics "$TRACKING,$KINEMATIC" --deadline "$deadline" > "$out/ready.txt" 2>&1; then
      ready=1
    fi
  fi
fi
t_ready="$(now)"
event t_ready "$t_ready"
event ready "$ready"
event time_to_ready_s "$(awk -v a="$t_launch" -v b="$t_ready" 'BEGIN{printf "%.3f", b-a}')"
[ "$ready" = 0 ] && [ "$status" = 0 ] && echo "run_stack.sh: not ready after $ready_s s (see ready.txt), starting the player" >&2
snapshot ready
cgroup_dump ready
# SETTLE_S more seconds on both sides, then the player: the nodes are in the graph, but DDS has not matched every reader and writer yet, and a sample sent
# before its reader matched is lost (the first GNSS pose reaches the EKF without its orientation then, and the tracker never gets its transform)
event settle_s "$settle_s"
sleep "$settle_s"
ps -eo pid,ppid,nlwp,rss,etimes,args --sort=pid > "$out/processes-ready.txt"

# ---------------------------------------------------------------- the window
gone=()
check_alive() {
  # a node, the launcher or the recorder that is not alive
  local name pid role
  while read -r name pid role _; do
    case "$name" in '#'*|'') continue ;; esac
    case "$role" in node|launcher|recorder) alive "$pid" || echo "$name" ;; esac
  done < "$pids"
}

if [ "$status" = 0 ]; then
  # the start snapshot comes BEFORE the player: the stack is idle after the settle, and nothing it does for the first input is left out of the window
  snapshot start
  t_play_start="$(now)"
  event t_play_start "$t_play_start"
  if [ "$layout" = hypha ]; then
    HYPHA_OPEN_LOOP=1 taskset -c "$player_cpus" hypha play --input "$bag" --clock --chunk 10 --rate 1 --topics "${INPUTS[@]}" \
      > "$out/node-logs/player.log" 2>&1 &
  else
    taskset -c "$player_cpus" ros2 bag play "$bag" --clock 100 -r 1 --disable-keyboard-controls --topics "${INPUTS[@]}" \
      > "$out/node-logs/player.log" 2>&1 &
  fi
  player_pid=$!
  add_pid player "$player_pid" player
  while alive "$player_pid"; do
    mapfile -t gone < <(check_alive)
    if [ "${#gone[@]}" -gt 0 ]; then
      status=3
      printf '%s\n' "${gone[@]}" >> "$out/gone.txt"
      echo "run_stack.sh: gone before the end of the window: ${gone[*]}" >&2
      kill -TERM "$player_pid" 2>/dev/null
      break
    fi
    sleep 0.25
  done
  wait "$player_pid"; player_rc=$?
  t_play_end="$(now)"
  snapshot end
  event t_play_end "$t_play_end"
  event player_rc "$player_rc"
  event window_s "$(awk -v a="$t_play_start" -v b="$t_play_end" 'BEGIN{printf "%.3f", b-a}')"
  [ "$status" = 0 ] && [ "$player_rc" != 0 ] && status=4
  # one more look: a node that died in the last quarter second
  if [ "$status" = 0 ]; then
    mapfile -t gone < <(check_alive)
    [ "${#gone[@]}" -gt 0 ] && { status=3; printf '%s\n' "${gone[@]}" >> "$out/gone.txt"; echo "run_stack.sh: gone at the end: ${gone[*]}" >&2; }
  fi
fi
cgroup_dump end
ps -eo pid,ppid,nlwp,rss,etimes,args --sort=pid > "$out/processes-end.txt"
{ df -k /dev/shm /tmp/iceoryx2 2>&1; echo; du -sk /dev/shm /tmp/iceoryx2 2>&1; echo; ls -la /dev/shm 2>&1 | head -50; } > "$out/shm-end.txt"
touch "$until_file"
sleep "$tail_s"      # the outputs of the last inputs reach the recorder
wait "$sampler_pid" 2>/dev/null
# the tail snapshot: the stack's work for the last inputs, after the player's exit. Task 5 reports start -> tail as the window of the stack's work
snapshot tail
event t_tail "$(now)"
# a node, the launcher or the recorder that is gone at the tail (the window's figures would be a node short): exit 3, like one gone in the window
if [ "$status" = 0 ]; then
  mapfile -t gone < <(check_alive)
  [ "${#gone[@]}" -gt 0 ] && { status=3; printf '%s\n' "${gone[@]}" >> "$out/gone.txt"; echo "run_stack.sh: gone at the tail: ${gone[*]}" >&2; }
fi
cgroup_dump after-tail
ps -eo pid,ppid,nlwp,rss,etimes,args --sort=pid > "$out/processes-tail.txt"
# a ros2 daemon that started during the run is a helper too
if [ "$layout" != hypha ]; then
  for p in $(pgrep -f -- '_ros2_daemon|ros2-daemon|ros2 daemon' || true); do
    grep -qE "^[^ ]+ $p " "$pids" || { add_pid ros2_daemon "$p" helper; event daemon_at_end 1; }
  done
fi
# every process of the container that is neither in pids.txt nor one of the runner's own tools: unlisted.txt (not empty = the run has a helper nobody measured)
awk -v pidfile="$pids" 'BEGIN { while ((getline line < pidfile) > 0) { split(line, f, " "); if (f[1] !~ /^#/) listed[f[2]] = 1 } }
  NR > 1 && !($1 in listed) {
    args = $0; sub(/^ *[0-9]+ +[0-9]+ +[0-9]+ +[0-9]+ +[0-9]+ +/, "", args)
    if (args ~ /run_stack\.sh|^ps -eo|^sleep |^pgrep |^awk |^sort |<defunct>/) next
    print }' "$out/processes-tail.txt" > "$out/unlisted.txt"
# ROS 2: do the parameters of the files stand on the nodes? Once per run, here, after the tail snapshot and the process listing: nothing sets a parameter at run time, so the
# check proves the same as before the player, and none of its work (a dozen DDS participants, a minute of CPU) is in the start-up, the settle or the window. A failure
# does not stop the run: the report makes it invalid (reason params).
if [ "$layout" != hypha ] && [ "$status" = 0 ]; then
  if taskset -c "$player_cpus" python3 "$here/ros2/verify_params.py" "$params" --defaults > "$out/verify_params.txt" 2>&1; then
    event params_check ok
  else
    event params_check failed
    echo "run_stack.sh: verify_params.py failed (see verify_params.txt)" >&2
  fi
fi
stop_all
trap - EXIT
[ -d "${ROS_LOG_DIR:-/nonexistent}" ] && cp -R "$ROS_LOG_DIR" "$out/node-logs/roslog" 2>/dev/null
event status "$status"
exit "$status"
