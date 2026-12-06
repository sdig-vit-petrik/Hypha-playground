#!/bin/sh
# The cost of the node on this machine, with the camera double: for each size, the node runs at 30 Hz
# for 20 s with a subscriber (arena_camera_probe), and the script prints what the probe counted, the
# CPU and memory of the node, and what the typed publish costs for a frame of that size
# (arena_camera_publish_bench). The numbers are rough: they depend on the load of the machine, which
# is printed.
#
#   HYPHA_DOMAIN=port_arena_camera test/performance.sh <build dir> [seconds]
set -eu

build="$1"
seconds="${2:-20}"
rate=30
work="$build/test_work"
mkdir -p "$work"
topic=/arena_camera_node/image_raw

cpu_seconds() { ps -o cputime= -p "$1" | awk -F: '{ s = 0; for (i = 1; i <= NF; i++) s = s * 60 + $i; print s }'; }
wall() { perl -MTime::HiRes=time -e 'printf "%.3f\n", time'; }

measure() {
  name="$1"; width="$2"; height="$3"; format="$4"; bits="$5"
  bytes=$((width * height * bits / 8))
  cat > "$work/performance.toml" <<EOF
frame_rate = $rate
image_max_bytes = $bytes
[node]
name = "arena_camera_node"
[ports.outputs.image_raw]
topic = "~/image_raw"
[ports.outputs.camera_info]
topic = "~/camera_info"
$(sed -n '/^\[ports.inputs.set_binning_request/,$p' "$(dirname "$0")/../config/arena_camera.toml" | sed '/^\[log\]/,$d')
EOF
  echo "== $name: ${width}x${height} $format, $bytes bytes a frame, $rate Hz for ${seconds} s; load $(uptime | sed 's/.*load averages*: //')"
  ARENA_FAKE_WIDTH=$width ARENA_FAKE_HEIGHT=$height ARENA_FAKE_PIXEL_FORMAT=$format \
    "$build/arena_camera_node" "$work/performance.toml" > "$work/performance_node.log" 2>&1 &
  node=$!
  "$build/arena_camera_probe" $topic "$seconds" > "$work/performance_probe.out" &
  probe=$!
  sleep 1
  cpu0=$(cpu_seconds $node); t0=$(wall); rss_max=0; footprint=""
  while kill -0 $probe 2>/dev/null; do
    rss=$(ps -o rss= -p $node | tr -d ' ')
    [ "$rss" -gt "$rss_max" ] && rss_max=$rss
    footprint=$(footprint -p $node 2>/dev/null | grep -m1 -o 'Footprint: [0-9.]* [A-Z]*' || true)
    sleep 1
  done
  cpu1=$(cpu_seconds $node); t1=$(wall)
  kill -TERM $node; wait $node || true
  echo "probe: $(cat "$work/performance_probe.out")"
  awk -v c0="$cpu0" -v c1="$cpu1" -v t0="$t0" -v t1="$t1" -v rss="$rss_max" \
    'BEGIN { printf "node: cpu %.1f %% of one core over %.1f s, resident %.0f MB at most (ps)\n", 100 * (c1 - c0) / (t1 - t0), t1 - t0, rss / 1024 }'
  echo "node: last $footprint (footprint, with the memory macOS compressed)"
  grep -c "did not get image" "$work/performance_node.log" | sed 's/^/node: grabs without an image: /'

  "$build/arena_camera_probe" $topic $((seconds + 2)) > "$work/performance_probe.out" &
  probe=$!
  sleep 0.5
  "$build/arena_camera_publish_bench" "$bytes" $rate "$seconds" | sed 's/^/bench: /'
  wait $probe
  echo "bench probe: $(cat "$work/performance_probe.out")"
  echo "load after: $(uptime | sed 's/.*load averages*: //')"
}

measure "5 MP mono8" 2448 2048 Mono8 8
measure "5 MP rgb8" 2448 2048 RGB8 24
measure "1 MP mono8" 1000 1000 Mono8 8
