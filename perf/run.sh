#!/usr/bin/env bash
# usage: perf/run.sh <arm6dof|nav2d|autoware|slung_load> <seconds> <out> [warm-up seconds, default 10]
#
# Runs the nodes of one system outside the lockstep, each started directly (no hypha launch, no tmux), and writes what
# each process used between the end of the warm-up and the end of the run (perf/README.md):
#   <out>/warm.txt, <out>/end.txt   one line per node: name pid cputime instructions cycles user_ns system_ns
#   <out>/<node>.log                the node's log
# arm6dof and nav2d run on host time, their plant as a rate cycle (SIM_HOST_TIME=1: apply perf/plants-host-time.patch to
# the build); autoware is an open-loop playback (HYPHA_OPEN_LOOP=1) of ISUZU_INPUT; slung_load flies its loop over and over in
# the open loop, on the /clock of its simulator at the speed of the wall clock.
#
# Environment:
#   BUILD         the build directory of the ports (default <repo>/build, as scripts/build.sh makes it)
#   HYPHA_PREFIX  the SDK (default <repo>/.sdk)
#   WRAP_ENV      variables set in every node only, e.g. "DYLD_INSERT_LIBRARIES=... ALLOC_DIR=..." or
#                 "DYLD_LIBRARY_PATH=<another sdk>/lib"; set here, inside the script, so that macOS does not strip them
#   ISUZU_INPUT   the recording of autoware (default: the bag1 route of the Isuzu data beside the Hypha checkout, 36.5 s of
#                 lidar; the slice and the bag4 route are shorter than a measurement)
set -uo pipefail

system=$1 seconds=$2 out=$3 warmup=${4:-10}
perf=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
repo=$(cd -- "$perf/.." && pwd -P)
build=${BUILD:-$repo/build}
sdk=${HYPHA_PREFIX:-$repo/.sdk}
mkdir -p "$out" && out=$(cd -- "$out" && pwd -P)
rusage=$("$perf/tool.sh" rusage) || exit 1

# every executable that scripts/build.sh made, and the tools of the SDK
path=$sdk/bin
for dir in "$build"/*/ "$build"/*/app/; do path=$path:${dir%/}; done
export PATH="$path:$PATH"
export HYPHA_DOMAIN="perf_$system"
unset HYPHA_USE_SIM_TIME HYPHA_OPEN_LOOP

names=()
pids=()
# start <name> <executable> <config> [VARIABLE=value ...]: a node, with WRAP_ENV and the variables given
start() {
    local name=$1 exe=$2 config=$3
    shift 3
    if ! command -v "$exe" > /dev/null; then
        echo "perf/run.sh: no $exe in $build: build its port with scripts/build.sh" >&2
        return
    fi
    (
        for variable in "$@" ${WRAP_ENV:-}; do export "${variable?}"; done
        exec "$exe" "$config"
    ) > "$out/$name.log" 2>&1 &
    names+=("$name")
    pids+=($!)
}

# The nodes of each system, as its launch file has them (foxglove_bridge, an observer, is left out).
case $system in
arm6dof)
    cd "$repo/systems/arm6dof" || exit 1
    start ur5e_sim ur5e_sim config/ur5e_sim.toml SIM_HOST_TIME=1
    sleep 0.5
    start ur5e_control ur5e_control config/ur5e_control.toml
    start robot_state_publisher robot_state_publisher config/robot_state_publisher.toml
    start safety_watchdog safety_watchdog config/safety_watchdog.toml
    start diagnostic_aggregator aggregator_node config/diagnostic_aggregator.toml
    ;;
nav2d)
    cd "$repo/systems/nav2d" || exit 1
    start nav2d_sim nav2d_sim config/nav2d_sim.toml SIM_HOST_TIME=1
    sleep 0.5
    start map_server map_server config/map_server.toml
    start robot_state_publisher robot_state_publisher config/robot_state_publisher.toml
    start nav2d_model nav2d_model config/nav2d_model.toml
    start ekf_localization_node ekf_localization_node config/ekf_localization_node.toml
    start twist_mux twist_mux config/twist_mux.toml
    start diagnostic_aggregator aggregator_node config/diagnostic_aggregator.toml
    sleep 1
    start amcl amcl config/amcl.toml
    sleep 1
    start move_base move_base config/move_base.toml
    start safety_watchdog safety_watchdog config/safety_watchdog.toml
    sleep 2
    start nav2d_mission nav2d_mission config/nav2d_mission_demo.toml
    ;;
autoware)
    cd "$repo/systems/autoware" || exit 1
    input=${ISUZU_INPUT:-$repo/../Hypha/data/isuzu/all-sensors-bag1/isuzu-localization-bag1.mcap}
    if [ ! -f "$input" ]; then
        echo "perf/run.sh: no recording $input: set ISUZU_INPUT" >&2
        exit 2
    fi
    lockstep_off=(HYPHA_USE_SIM_TIME=1 HYPHA_OPEN_LOOP=1)
    start crop_box_filter autoware_crop_box_filter config/crop_box_filter.toml "${lockstep_off[@]}"
    start ground_filter autoware_ground_filter config/ground_filter.toml "${lockstep_off[@]}"
    start euclidean_cluster autoware_voxel_grid_based_euclidean_cluster config/voxel_grid_based_euclidean_cluster.toml "${lockstep_off[@]}"
    start shape_estimation autoware_shape_estimation config/shape_estimation.toml "${lockstep_off[@]}"
    start detected_object_feature_remover autoware_detected_object_feature_remover config/detected_object_feature_remover.toml "${lockstep_off[@]}"
    start multi_object_tracker autoware_multi_object_tracker config/multi_object_tracker.toml "${lockstep_off[@]}"
    start occupancy_grid_map autoware_probabilistic_occupancy_grid_map config/occupancy_grid_map.toml "${lockstep_off[@]}"
    start map_projection_loader autoware_map_projection_loader config/map_projection_loader.toml "${lockstep_off[@]}"
    start lvx_client applanix_lvx_client_replay config/lvx_client.toml "${lockstep_off[@]}"
    start isuzu_initializer autoware_isuzu_initializer config/isuzu_initializer.toml "${lockstep_off[@]}"
    start gyro_odometer autoware_gyro_odometer config/gyro_odometer.toml "${lockstep_off[@]}"
    start gnss_poser autoware_gnss_poser config/gnss_poser.toml "${lockstep_off[@]}"
    start ekf_localizer autoware_ekf_localizer config/ekf_localizer.toml "${lockstep_off[@]}"
    sleep 4
    (
        export HYPHA_OPEN_LOOP=1
        for variable in ${WRAP_ENV:-}; do export "${variable?}"; done
        exec hypha play --input "$input" \
            --clock --chunk 20 --rate 1 --topics /tf_static /lvx_client/gsof/ins_solution_49 \
            /lvx_client/gsof/ins_solution_rms_50 /sensing/imu/imu_data /sensing/lidar/concatenated/pointcloud
    ) > "$out/player.log" 2>&1 &
    names+=(player)
    pids+=($!)
    ;;
slung_load)
    cd "$repo/systems/slung_load" || exit 1
    start slung_load_sim slung_load_sim config/slung_load_sim.toml HYPHA_OPEN_LOOP=1
    lockstep_off=(HYPHA_USE_SIM_TIME=1 HYPHA_OPEN_LOOP=1)
    for i in 1 2 3 4; do
        start "uav_estimator$i" uav_estimator "config/uav_estimator$i.toml" "${lockstep_off[@]}"
        start "uav_controller$i" uav_controller "config/uav$i.toml" "${lockstep_off[@]}"
    done
    for node in load_estimator formation_mpc flight_supervisor slung_load_view slung_load_mission; do
        start "$node" "$node" "config/$node.toml" "${lockstep_off[@]}"
    done
    ;;
*)
    echo "usage: perf/run.sh <arm6dof|nav2d|autoware|slung_load> <seconds> <out> [warm-up seconds]" >&2
    exit 2
    ;;
esac

# a unit of the launch file that this script does not start is named, so the lists above follow the system
python3 - "$repo/systems/$system/launch/$system.toml" "${names[@]}" <<'EOF'
import sys
try:
    import tomllib
except ImportError:  # Python before 3.11: no check
    sys.exit(0)
units = {unit["name"] for unit in tomllib.load(open(sys.argv[1], "rb")).get("units", [])}
missing = sorted(units - set(sys.argv[2:]) - {"foxglove_bridge"})
if missing:
    print(f"perf/run.sh: the launch file has units this script does not start: {', '.join(missing)}", file=sys.stderr)
EOF

# snapshot <file>: the time, then what each process used so far
snapshot() {
    {
        perl -MTime::HiRes=time -e 'printf "# time %.3f\n", time'
        for i in "${!pids[@]}"; do
            echo "${names[$i]} ${pids[$i]} $(ps -o time= -p "${pids[$i]}" 2> /dev/null | tr -d ' ' || true) $("$rusage" "${pids[$i]}" | cut -d' ' -f2-)"
        done
    } > "$1"
}

sleep "$warmup"
snapshot "$out/warm.txt"
sleep "$seconds"
snapshot "$out/end.txt"
for i in "${!pids[@]}"; do
    kill -0 "${pids[$i]}" 2> /dev/null || echo "perf/run.sh: ${names[$i]} exited before the end (its log: $out/${names[$i]}.log)" >&2
done
kill -INT "${pids[@]}" 2> /dev/null
sleep 2
kill -KILL "${pids[@]}" 2> /dev/null
wait 2> /dev/null
exit 0
