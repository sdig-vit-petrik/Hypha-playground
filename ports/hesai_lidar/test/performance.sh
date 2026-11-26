#!/usr/bin/env bash
# usage (in the Hypha builder container, with the port built): performance.sh [seconds]
#
#   scripts/in-container.sh hesai_lidar bash /repo/ports/hesai_lidar/test/performance.sh
#
# Runs the driver node on the synthetic PandarXT-32 capture of make_xt32_pcap.py, 100 frames
# played in a loop at the rate of the sensor (10 Hz, 64000 points, 1.66 MB a frame), and
# measures it with the Hypha tools and ps. Three runs, each on its own bus domain:
#
#   rate     `hypha topic hz` and `bw` of the cloud, the process CPU and resident memory
#            (compare/sample_process.sh, once a second for [seconds], default 30), `hypha node
#            info`, `~/state`, and the CPU of each thread (ps -L).
#   latency  the send stamp of the frames (`hypha topic echo -p`, column %time) against the log
#            line of the SDK callback that made each one.
#   overload the capture played as fast as the SDK reads it, with a hand-over of depth 2
#            (the test EveryCloudOfAFastPlayIsReceivedOrCounted): the clouds the SDK made, those
#            received, those lost at the subscriber, those dropped by the hand-over.
#
# The results are left in /work/performance and summarised on standard output. A host that
# also runs other work makes every number preliminary; the load average is printed first.
set -euo pipefail

seconds="${1:-30}"
out=/work/performance
hypha="$SDK/prefix/bin/hypha"
node="$PORT_BUILD/hesai_ros_driver_node"
test_dir=/repo/ports/hesai_lidar/test
mkdir -p "$out"
export HESAI_TEST_DIR="$test_dir" HESAI_TEST_PCAP="$out/xt32_100.pcap"

echo "load average of the container at the start: $(cut -d' ' -f1-3 /proc/loadavg)"
python3 "$test_dir/make_xt32_pcap.py" "$HESAI_TEST_PCAP" 100
echo "capture: $(stat -c %s "$HESAI_TEST_PCAP") bytes, 100 frames of 250 packets of 1080 bytes"

# config <file> <line from test/pcap_node.toml> <replacement>...: the test's parameter file with replaced lines.
config() {
  local file="$1"
  shift
  cp "$test_dir/pcap_node.toml" "$file"
  while [ "$#" -gt 0 ]; do
    sed -i "s|^$1\$|$2|" "$file"
    shift 2
  done
}

# start <name> <parameter file>: the node in the background; its pid is in $pid, its log in $out/<name>.log.
start() {
  export HYPHA_DOMAIN="perf_$1"
  "$node" "$2" > "$out/$1.log" 2>&1 &
  pid=$!
}

# stop <name>: ends the node with SIGTERM (a background job of a script ignores SIGINT).
stop() {
  kill -TERM "$pid"
  wait "$pid" || true
  grep "hand-over:" "$out/$1.log" | sed 's/^[^ ]* //'
}

echo "== rate: the sensor's rate, $seconds s"
config "$out/rate.toml" "pcap_play_in_loop = false" "pcap_play_in_loop = true"
start rate "$out/rate.toml"
sleep 5
cp /proc/loadavg "$out/rate_load.txt"
before=$(grep -c "raw frame" "$out/rate.log")
/repo/compare/sample_process.sh "$pid" "$seconds" "$out/rate_cpu.txt" &
sampler=$!
timeout "$((seconds + 2))" "$hypha" topic hz /lidar_points --window 50 > "$out/rate_hz.txt" 2>&1 &
hz=$!
timeout "$((seconds + 2))" "$hypha" topic bw /lidar_points > "$out/rate_bw.txt" 2>&1 &
bw=$!
sleep "$((seconds / 2))"
"$hypha" node info hesai_ros_driver_node > "$out/rate_node_info.txt" 2>&1 || true
wait "$sampler"
after=$(grep -c "raw frame" "$out/rate.log")
ps -L -o tid,pcpu,rss,comm -p "$pid" > "$out/rate_threads.txt"
"$hypha" topic echo /hesai_ros_driver_node/state --count 1 > "$out/rate_state.txt" 2>&1 || true
wait "$hz" "$bw" || true
stop rate
echo "frames the SDK made in the sampled $seconds s: $((after - before))"
echo "-- hypha topic hz (last report)"; tail -3 "$out/rate_hz.txt"
echo "-- hypha topic bw (last report)"; tail -2 "$out/rate_bw.txt"
echo "-- process CPU share and resident memory, once a second"
python3 - "$out/rate_cpu.txt" <<'PY'
import sys
lines = open(sys.argv[1]).read().splitlines()
ticks_per_s = float(lines[0].split()[-1])
rows = [line.split() for line in lines[1:]]
shares = [(float(b[1]) - float(a[1])) / ticks_per_s / (float(b[0]) - float(a[0])) * 100.0 for a, b in zip(rows, rows[1:])]
shares.sort()
print(f"CPU of the process: median {shares[len(shares) // 2]:.0f} %  max {shares[-1]:.0f} %  (100 % is one core)")
print(f"resident memory: {int(rows[0][2]) / 1024:.0f} MB at the first sample, {int(rows[-1][2]) / 1024:.0f} MB at the last")
PY
echo "-- threads of the process (ps -L; %CPU is the average over the life of the thread)"; cat "$out/rate_threads.txt"
echo "-- hypha node info"; cat "$out/rate_node_info.txt"
echo "-- ~/state"; cat "$out/rate_state.txt"

echo "== latency: callback log line to the send stamp"
config "$out/latency.toml" "pcap_play_in_loop = false" "pcap_play_in_loop = true"
start latency "$out/latency.toml"
sleep 5
timeout 120 "$hypha" topic echo -p /lidar_points --count 40 2> /dev/null | cut -d, -f1 > "$out/latency_stamps.csv"
stop latency
python3 - "$out/latency.log" "$out/latency_stamps.csv" <<'PY'
import bisect, datetime, re, statistics, sys
# The log time of each "raw frame" line, in ms since the epoch (the log has 1 ms steps).
times = []
for line in open(sys.argv[1]):
    match = re.match(r"\[(\S+)Z\] \[INFO\] \[hesai_ros_driver_node\] raw frame", line)
    if match:
        moment = datetime.datetime.fromisoformat(match.group(1) + "+00:00")
        times.append(moment.timestamp() * 1000.0)
stamps = [int(line) / 1e6 for line in list(open(sys.argv[2]))[1:] if line.strip()]
delays = []
for stamp in stamps:
    at = bisect.bisect_right(times, stamp) - 1
    if at >= 0:
        delays.append(stamp - times[at])
delays.sort()
print(f"frames matched: {len(delays)} of {len(stamps)}")
print(f"log line to send stamp [ms], log line floored to 1 ms: min {delays[0]:.1f}  median {statistics.median(delays):.1f}  p90 {delays[int(len(delays) * 0.9) - 1]:.1f}  max {delays[-1]:.1f}")
PY

echo "== overload: the capture as fast as the SDK reads it, hand-over depth 2 (hesai_driver_test)"
export HYPHA_DOMAIN=perf_overload
"$PORT_BUILD/hesai_driver_test" --gtest_filter=DriverTest.EveryCloudOfAFastPlayIsReceivedOrCounted | grep -E "^made|OK|FAILED"
