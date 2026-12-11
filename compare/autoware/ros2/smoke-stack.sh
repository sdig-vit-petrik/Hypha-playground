#!/usr/bin/env bash
# The stack of stack.launch.py on the first seconds of the Isuzu bag, in the image: the parameters reach the nodes, the tracker and the EKF
# publish at their rates. Exit 1 when a parameter did not arrive or an output is silent.
#
# <bag dir> is the bag of xyzirc_bag.py (the cloud as XYZIRC, which the ground filter requires; BAG=<path> overrides /bag). The player's /clock is
# CLOCK Hz (default 100, as on the Hypha side: 10 ms chunks; the player default of 40 Hz makes the 50 Hz timer of the EKF fire at 40 Hz).
#   docker run --rm -v $PWD:/repo:ro -v <bag dir>:/bag:ro -v <dir of params.py's files>:/params:ro -e OUT=/out -v <out>:/out <image> \
#       /repo/compare/autoware/ros2/smoke-stack.sh composable|multiprocess [seconds of the bag, default 20]
#
# (params.py runs on the host: Python 3.11+ for tomllib; `python3 compare/autoware/params.py systems/autoware/config <dir>`.)
layout="${1:?composable or multiprocess}"
seconds="${2:-20}"
bag="${BAG:-/bag}"
clock="${CLOCK:-100}"
params="${PARAMS:-/params}"
out="${OUT:-/tmp/smoke-$layout}"
mkdir -p "$out"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /opt/autoware/install/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file:///repo/compare/autoware/ros2/cyclonedds.xml"

ros2 launch /repo/compare/autoware/ros2/launch/stack.launch.py "layout:=$layout" "params:=$params" >"$out/launch.log" 2>&1 &
launch_pid=$!
player_pid=""
cleanup() {
  [ -n "$player_pid" ] && kill -INT "$player_pid" 2>/dev/null
  kill -INT "$launch_pid" 2>/dev/null
  sleep 3
  kill -KILL "$launch_pid" 2>/dev/null
  kill -KILL "$player_pid" 2>/dev/null
}
trap cleanup EXIT

# 12 nodes of the stack, then a few seconds for the discovery
for _ in $(seq 1 90); do
  count="$(ros2 node list 2>/dev/null | grep -cE '/(crop_box_filter|ground_filter|voxel_grid_based_euclidean_cluster|shape_estimation|detected_object_feature_remover|multi_object_tracker|map_projection_loader|lvx_client|gnss_poser|gyro_odometer|ekf_localizer|isuzu_initializer)$')"
  [ "$count" -ge 12 ] && break
  sleep 1
done
echo "nodes up: $count of 12 ($layout)"
sleep 3
status=0

echo "== parameters on the nodes"
python3 /repo/compare/autoware/ros2/verify_params.py "$params" --defaults >"$out/params.txt" 2>&1 || status=1
grep -E "^(ok|FAIL|     )" "$out/params.txt"

echo "== processes"
ps -eo pid,nlwp,rss,args --sort=-rss | grep -E "autoware|compare_adapters|component_container|crop_box|gnss_poser|ground_filter|lvx|isuzu|ros2 launch" | grep -v grep | awk '{printf "%s threads=%s rss_kb=%s %s\n",$1,$2,$3,$4}' | tee "$out/processes.txt"

echo "== play $seconds s"
ros2 bag play "$bag" --clock "$clock" -r 1 --topics /sensing/lidar/concatenated/pointcloud /sensing/imu/imu_data \
  /lvx_client/gsof/ins_solution_49 /lvx_client/gsof/ins_solution_rms_50 /tf_static >"$out/play.log" 2>&1 &
player_pid=$!
sleep 4
window=$((seconds - 6))
timeout "$((window + 5))" ros2 topic hz /perception/object_recognition/tracking/objects --window 50 >"$out/hz_tracking.txt" 2>&1 &
timeout "$((window + 5))" ros2 topic hz /localization/kinematic_state --window 200 >"$out/hz_kinematic.txt" 2>&1 &
sleep 2
for t in /lvx_client/gsof/ins_solution_49 /lvx_client/gsof/ins_solution_rms_50; do
  echo "== topic info -v $t"
  ros2 topic info -v "$t" 2>&1 | grep -E "Topic type|Publisher count|Subscription count|Node name|QoS|Reliability|History|Depth|Durability" | paste -sd' ' | sed 's/Node name:/\n  Node name:/g'
  echo
done
sleep "$((window - 2))"
echo "== rates (last line of each hz run)"
for f in tracking kinematic; do
  line="$(grep -E "average rate" "$out/hz_$f.txt" | tail -1)"
  echo "$f: ${line:-NO MESSAGES}"
  [ -z "$line" ] && status=1
done
echo "== log problems"
grep -hiE "error|warn|exception|died|failed|mismatch" "$out/launch.log" | sort | uniq -c | sort -rn | head -20
exit "$status"
