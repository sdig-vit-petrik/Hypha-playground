#!/usr/bin/env bash
# usage (in the Hypha builder container, with the port built): performance.sh [seconds]
#
#   scripts/in-container.sh livox_hap bash /repo/ports/livox_hap/test/performance.sh
#
# Runs the driver node against the simulated HAP at the rate of a HAP, 452,000 points a second in
# packets of 96 (wiki 2.3, 4,708 packets a second: one every 212.4 us), and measures the node with
# the Hypha tools and ps. Two passes, each on its own bus domain and with its own simulator:
#
#   sync     the lidar stamps its points (gPTP): the frames are cut at the 100 ms lines of its stamps.
#   nosync   the lidar does not: the node stamps the points on arrival and cuts frames by its clock.
#
# In each pass:
#   rate     `hypha topic hz` and `bw` of the cloud, `hz` of the IMU, the process CPU and resident
#            memory (compare/sample_process.sh, once a second for [seconds], default 30), `hypha
#            node info`, `~/state`, and the CPU of each thread (ps -L).
#   latency  the frames that `hypha topic echo -p` printed (test/frames_report.py): the send stamp
#            of a frame (column %time) minus the time at which the simulator sent the last packet
#            of the frame (--send-times of the simulator); with a synchronised lidar also whether
#            each printed frame is one that the stamps cut.
#
# After the two passes the test EveryFrameOfAStreamAtTheRateOfTheLidarArrives runs at the same rate
# for the same time: a subscriber receives every frame, so any packet lost on the way shows as a
# frame of another width.
#
# The results are left in /work/performance and summarised on standard output. A host that also
# runs other work makes every number preliminary; the load average is printed first.
set -euo pipefail

seconds="${1:-30}"
out=/work/performance
hypha="$SDK/prefix/bin/hypha"
node="$PORT_BUILD/livox_ros_driver2_node"
simulator="$PORT_BUILD/livox_hap_simulator"
test_dir=/repo/ports/livox_hap/test
mkdir -p "$out"
export LIVOX_TEST_HOST_IP="$(hostname -i | cut -d' ' -f1)"

echo "load average of the container at the start: $(cut -d' ' -f1-3 /proc/loadavg)"

# pass <name> <time type>: one pass; the node's parameter file is test/node.toml.
pass() {
  local name="$1" time_type="$2"
  echo "================ pass $name (time type $time_type)"
  export HYPHA_DOMAIN="perf_$name"
  "$simulator" --time-type="$time_type" --start-delay-ms=500 --summary="$out/$name.sim.txt" \
    --send-times="$out/$name.sim.times" > "$out/$name.sim.log" 2>&1 &
  local sim=$!
  "$node" "$test_dir/node.toml" > "$out/$name.node.log" 2>&1 &
  local pid=$!
  sleep 9
  cp /proc/loadavg "$out/$name.load.txt"

  /repo/compare/sample_process.sh "$pid" "$seconds" "$out/$name.cpu.txt" &
  local sampler=$!
  timeout "$((seconds + 2))" "$hypha" topic hz /livox/lidar --window 20 > "$out/$name.hz.txt" 2>&1 &
  local hz=$!
  timeout "$((seconds + 2))" "$hypha" topic bw /livox/lidar > "$out/$name.bw.txt" 2>&1 &
  local bw=$!
  timeout "$((seconds + 2))" "$hypha" topic hz /livox/imu --window 200 > "$out/$name.imu_hz.txt" 2>&1 &
  local imu=$!
  sleep "$((seconds / 2))"
  "$hypha" node info livox_lidar_publisher > "$out/$name.node_info.txt" 2>&1 || true
  "$hypha" topic echo /livox_lidar_publisher/state --count 1 > "$out/$name.state.txt" 2>&1 || true
  ps -L -o tid,pcpu,rss,comm -p "$pid" > "$out/$name.threads.txt"
  ls -l /dev/shm > "$out/$name.shm.txt" 2>&1 || true
  wait "$sampler"
  wait "$hz" "$bw" "$imu" || true

  # The frames, for the loss and the latency: only the first columns of each row are read.
  timeout 120 "$hypha" topic echo -p /livox/lidar --count 40 2> /dev/null | cut -d, -f1-60 > "$out/$name.frames.csv" || true

  kill -TERM "$pid"
  wait "$pid" || true
  kill -TERM "$sim"
  wait "$sim" || true

  echo "-- simulator: $(tr '\n' ' ' < "$out/$name.sim.txt" | cut -c1-200)"
  echo "-- node, at its end: $(grep 'hand-over:' "$out/$name.node.log" | sed 's/^[^ ]* //')"
  echo "-- hypha topic hz /livox/lidar (last report)"; tail -2 "$out/$name.hz.txt"
  echo "-- hypha topic hz /livox/imu (last report)"; tail -2 "$out/$name.imu_hz.txt"
  echo "-- hypha topic bw /livox/lidar (last report)"; tail -2 "$out/$name.bw.txt"
  python3 - "$out/$name.cpu.txt" <<'PY'
import sys
lines = open(sys.argv[1]).read().splitlines()
ticks_per_s = float(lines[0].split()[-1])
rows = [line.split() for line in lines[1:]]
shares = [(float(b[1]) - float(a[1])) / ticks_per_s / (float(b[0]) - float(a[0])) * 100.0 for a, b in zip(rows, rows[1:])]
shares.sort()
print(f"-- CPU of the process: median {shares[len(shares) // 2]:.0f} %  max {shares[-1]:.0f} %  (100 % is one core)")
print(f"-- resident memory: {int(rows[0][2]) / 1024:.0f} MB at the first sample, {int(rows[-1][2]) / 1024:.0f} MB at the last")
PY
  echo "-- threads of the process (ps -L; %CPU is the average over the life of the thread)"; cat "$out/$name.threads.txt"
  echo "-- shared memory of the node's topics"; grep -E "iox2|livox" "$out/$name.shm.txt" | awk '{print $5, $9}' | sort -rn | head -4
  echo "-- load average at the start of the sampling: $(cut -d' ' -f1-3 "$out/$name.load.txt")"
  python3 "$test_dir/frames_report.py" "$out/$name.frames.csv" "$out/$name.sim.times" "$time_type"
}

pass sync 1
pass nosync 0

echo "================ every frame of a stream of $((seconds * 4708)) packets, at the rate of the lidar"
export HYPHA_DOMAIN=perf_rate LIVOX_TEST_PACKETS="$((seconds * 4708))"
"$PORT_BUILD/livox_hap_driver_test" --gtest_filter=DriverTest.EveryFrameOfAStreamAtTheRateOfTheLidarArrives | grep -E "^[0-9]+ frames|OK|FAILED|Failure"
echo "load average of the container at the end: $(cut -d' ' -f1-3 /proc/loadavg)"
