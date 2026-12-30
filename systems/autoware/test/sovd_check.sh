#!/usr/bin/env bash
# usage: sovd_check.sh
#
# An end-to-end check of hypha_sovd (Hypha #822) on the Autoware stack: it starts launch/launch.sh (the bag loops), reads the
# server's routes, makes faults happen and follows each through its life, and stops the stack. Not a ctest: it needs tmux,
# jq, lsof and the whole stack (./build.sh autoware), and runs about a minute. Each step prints PASS or FAIL; the exit status is the number of FAILs.
#
#   NODE_DEAD               the EKF is stopped (SIGSTOP) until it is silent for 3 s of /clock, then continued (SIGCONT). It runs
#                           outside the lockstep here (AUTOWARE_EKF_OPEN_LOOP=1), so /clock goes on without it
#   CHECK:localization/ekf  the EKF's merged diagnostic, a hypha check: the EKF is killed and restarted by the launch, comes up
#                           deactivated ("process is not activated"), and is activated again at the next loop of the bag
#   the fault memory        hypha_sovd is killed and restarted by the launch; the stored faults are read back from its file
#   no fault                occupancy_grid_map, in the lockstep, is stopped: /clock stops with it, and a stopped /clock makes no node
#                           silent. Last, because the player ends the replay after 5 s without progress
#
# HYPHA_PREFIX names the SDK the stack was built against (as for build.sh). SOVD_KEEP=1 leaves the stack running at the end, to
# look with a browser or the ros2_medkit web UI; launch/launch.sh down stops it.
set -uo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
launch="$here/../launch/launch.sh"
export SOVD_PORT="${SOVD_PORT:-8769}"
export SOVD_STATE_DIR="${SOVD_STATE_DIR:-$(mktemp -d -t sovd-state)}"
export AUTOWARE_EKF_OPEN_LOOP=1
api="http://127.0.0.1:$SOVD_PORT/api/v1"
events="$(mktemp -t sovd-events)"
failures=0

pass() { echo "PASS  $*"; }
fail() { echo "FAIL  $*"; failures=$((failures + 1)); }
step() { echo; echo "== $*"; }

get() { curl -s --max-time 5 "$api$1"; }
status_of() { curl -s -o /dev/null -w '%{http_code}' --max-time 5 -X "${2:-GET}" "$api$1"; }

# wait_for SECONDS DESCRIPTION COMMAND...: runs the command every second until it succeeds
wait_for() {
  local limit=$1 what=$2
  shift 2
  for ((i = 0; i < limit; i++)); do
    if "$@" > /dev/null 2>&1; then
      pass "$what (${i} s)"
      return 0
    fi
    sleep 1
  done
  fail "$what: not within $limit s"
  return 1
}

# app_of EXECUTABLE: the id of the online app whose executable path ends in that name
app_of() {
  get /apps | jq -r --arg exe "$1" '.items[] | select(.["x-medkit"].is_online) | .id' | while read -r id; do
    if get "/apps/$id" | jq -e --arg exe "$1" '.description | endswith("/" + $exe) or . == $exe' > /dev/null; then
      echo "$id"
      return
    fi
  done
}

# fault_status APP CODE: the status of that stored fault, or nothing
fault_status() {
  get "/apps/$1/faults" | jq -r --arg code "$2" '.items[] | select(.fault_code == $code) | .status'
}
fault_is() { [ "$(fault_status "$1" "$2")" = "$3" ]; }
# dead_apps: the apps that are NODE_DEAD now
dead_apps() { get "/faults?status=confirmed" | jq -r '.items[] | select(.fault_code == "NODE_DEAD") | .reporting_sources[0]'; }
show_fault() {
  get "/apps/$1/faults/$(jq -rn --arg c "$2" '$c | @uri')" |
    jq -c '{code: .item.code, status: .item.status, severity: .item.severity, message: .["x-medkit"].message, count: .["x-medkit"].occurrence_count}'
}

# pid_of APP: the pid the server reports for it (pgrep -f would find the launch's supervisor of the unit first)
pid_of() { get "/apps/$1/data/pid" | jq -r '.data.value // empty'; }
# open_stream [LAST-EVENT-ID]: reads the fault stream into $events from here on
open_stream() {
  [ -n "${stream_pid:-}" ] && kill "$stream_pid" 2> /dev/null
  curl -s -N --max-time 600 ${1:+-H "Last-Event-ID: $1"} "$api/faults/stream" >> "$events" &
  stream_pid=$!
}

cleanup() {
  # a stopped process does not end with the stack
  [ -n "${stopped_pid:-}" ] && kill -CONT "$stopped_pid" 2> /dev/null
  [ -n "${stream_pid:-}" ] && kill "$stream_pid" 2> /dev/null
  if [ -n "${SOVD_KEEP:-}" ]; then
    echo; echo "SOVD_KEEP: the stack runs on; $api, the memory in $SOVD_STATE_DIR. Stop it with: $launch down"
  else
    "$launch" down > /dev/null 2>&1
  fi
  rm -f "$events"
}
trap cleanup EXIT

step "start the stack (ISUZU_DELAY=2, the bag loops), the fault memory in $SOVD_STATE_DIR"
"$launch" down > /dev/null 2>&1
ISUZU_DELAY="${ISUZU_DELAY:-2}" "$launch" up > /dev/null || { fail "launch.sh up"; exit 1; }
wait_for 30 "GET /health answers" sh -c "[ \"\$(curl -s -o /dev/null -w '%{http_code}' $api/health)\" = 200 ]" || exit 1
get /health | jq -c .
get /version-info | jq -c .

step "discovery: every node of the stack is an app"
online_apps() { [ "$(get /apps | jq '[.items[] | select(.["x-medkit"].is_online)] | length')" -ge 26 ]; }
wait_for 60 "26 or more apps online" online_apps
get /apps | jq -r '.items[] | "  \(.id)\t\(if .["x-medkit"].is_online then "online" else "offline" end)"' | sort
[ "$(get /components | jq '.items | length')" = 1 ] && pass "one component (the host)" || fail "/components: $(get /components)"
[ "$(get /areas | jq '.items | length')" = 0 ] && pass "/areas is empty" || fail "/areas: $(get /areas)"
[ "$(status_of /apps/no_such_node)" = 404 ] && pass "an unknown app answers 404" || fail "an unknown app answers $(status_of /apps/no_such_node)"

ekf=$(app_of autoware_ekf_localizer)
grid=$(app_of autoware_probabilistic_occupancy_grid_map)
[ -n "$ekf" ] && [ -n "$grid" ] && pass "the EKF is app '$ekf', the grid map app '$grid'" || { fail "the EKF or the grid map is not an app"; exit "$failures"; }

step "data: what $ekf runs and what it publishes"
get "/apps/$ekf/data" | jq -c '[.items[] | {id, category}]'
pid=$(pid_of "$ekf")
[ "$(ps -o comm= -p "$pid" 2> /dev/null | xargs basename 2> /dev/null)" = autoware_ekf_localizer ] &&
  pass "identData pid $pid is the EKF's process" || fail "identData pid '$pid' is $(ps -o comm= -p "$pid")"
# the EKF's nav_msgs/Odometry (upstream's kinematic_state)
topic=$(get "/apps/$ekf/data" | jq -r '[.items[] | select(.category == "currentData") | .id] | map(select(endswith("/kinematic_state"))) | first // empty')
if [ -n "$topic" ]; then
  escaped=$(jq -rn --arg t "$topic" '$t | @uri')
  # the EKF publishes once the first GNSS fix has activated it
  has_sample() { get "/apps/$ekf/data/$escaped" | jq -e '.data.pose.pose.position.x'; }
  wait_for 20 "$topic has a sample" has_sample
  answer=$(get "/apps/$ekf/data/$escaped")
  if echo "$answer" | jq -e '.data.pose.pose.position.x' > /dev/null; then
    pass "a sample of $topic, decoded: $(echo "$answer" | jq -c '.data.pose.pose.position')"
  else
    fail "the sample of $topic: $answer"
  fi
else
  fail "no kinematic_state in the EKF's currentData"
fi

step "the faults of the start, then a clear: the faults below are the test's own"
sleep 3
get /faults | jq -r '.items[] | "  \(.reporting_sources[0]) \(.fault_code) \(.status.aggregatedStatus): \(.description)"'
[ "$(status_of /faults DELETE)" = 204 ] && pass "DELETE /faults answers 204" || fail "DELETE /faults"
# The fault stream, read from here to the end: its events are checked at the end.
open_stream

step "NODE_DEAD: $ekf stopped (SIGSTOP) until it is silent, then continued"
stopped_pid=$(pid_of "$ekf")
kill -STOP "$stopped_pid"
wait_for 30 "NODE_DEAD of $ekf is CONFIRMED" fault_is "$ekf" NODE_DEAD CONFIRMED
show_fault "$ekf" NODE_DEAD
# the perception has STATE faults of its own: the slice holds clouds and images in its first 0.5 s only
others=$(dead_apps | grep -vx "$ekf" | xargs)
[ -z "$others" ] && pass "no other app is NODE_DEAD while $ekf is stopped" || fail "NODE_DEAD while $ekf is stopped: $others"
kill -CONT "$stopped_pid"
stopped_pid=
wait_for 20 "NODE_DEAD of $ekf passed (PREPASSED) and stays stored" fault_is "$ekf" NODE_DEAD PREPASSED
show_fault "$ekf" NODE_DEAD

step "CHECK:localization/ekf: the EKF killed, restarted by the launch deactivated"
ekf_pid=$(pid_of "$ekf")
echo "  SIGKILL pid $ekf_pid ($(ps -o comm= -p "$ekf_pid"))"
kill -KILL "$ekf_pid"
wait_for 30 "CHECK:localization/ekf of $ekf is CONFIRMED" fault_is "$ekf" CHECK:localization/ekf CONFIRMED &&
  show_fault "$ekf" CHECK:localization/ekf
wait_for 120 "CHECK:localization/ekf passed: the EKF was activated again (the next loop of the bag)" \
  fault_is "$ekf" CHECK:localization/ekf PREPASSED
show_fault "$ekf" CHECK:localization/ekf

step "the fault memory: hypha_sovd killed and restarted by the launch"
before=$(get /faults | jq -c '[.items[] | {fault_code, source: .reporting_sources[0]}] | sort')
last_id=$(grep '^id:' "$events" | tail -1 | cut -d' ' -f2)
kill -KILL "$(lsof -t -iTCP:"$SOVD_PORT" -sTCP:LISTEN)"
sleep 2
wait_for 30 "GET /health answers again" sh -c "[ \"\$(curl -s -o /dev/null -w '%{http_code}' $api/health)\" = 200 ]"
# the stream closed with the server: open it again, after the last event seen
open_stream "$last_id"
after=$(get /faults | jq -c '[.items[] | {fault_code, source: .reporting_sources[0]}] | sort')
# a fault that is active again after the start may have come back as well: every fault stored before is still there
if jq -en --argjson b "$before" --argjson a "$after" '$b - $a | length == 0' > /dev/null; then
  pass "the stored faults are read back: $before"
else
  fail "before the restart $before, after $after"
fi
ls -l "$SOVD_STATE_DIR"

step "clear"
[ "$(status_of "/apps/$ekf/faults/NODE_DEAD" DELETE)" = 204 ] && pass "DELETE one fault answers 204" || fail "DELETE one fault"
[ -z "$(fault_status "$ekf" NODE_DEAD)" ] && pass "NODE_DEAD of $ekf is gone" || fail "NODE_DEAD of $ekf: $(fault_status "$ekf" NODE_DEAD)"
[ "$(status_of /faults DELETE)" = 204 ] && pass "DELETE /faults answers 204" || fail "DELETE /faults"
left=$(get /faults | jq '.items | length')
[ "$left" = 0 ] && pass "no fault is stored" || echo "  $left faults stored again (they fail still): $(get /faults | jq -c '[.items[].fault_code]')"

step "no fault: $grid stopped (SIGSTOP) in the lockstep, and /clock with it"
stopped_pid=$(pid_of "$grid")
kill -STOP "$stopped_pid"
sleep 8
dead=$(dead_apps | xargs)
[ -z "$dead" ] && pass "8 s without /clock make no node silent" || fail "NODE_DEAD while /clock is stopped: $dead"
kill -CONT "$stopped_pid"
stopped_pid=

step "the fault stream"
sleep 1
grep '^event:' "$events" | sort | uniq -c
for event in fault_confirmed fault_updated fault_cleared; do
  grep -q "^event: $event" "$events" && pass "the stream sent $event" || fail "the stream sent no $event"
done

echo
echo "sovd_check.sh: $failures failed"
exit "$failures"
