# Hypha playground

[![ports](https://github.com/sdig-vit-petrik/Hypha-playground/actions/workflows/ports.yml/badge.svg?branch=main)](https://github.com/sdig-vit-petrik/Hypha-playground/actions/workflows/ports.yml)

Real ROS 1 packages ported to [Hypha](https://github.com/sdig-vit-petrik/Hypha). Each port keeps
the upstream logic, replaces the ROS glue with the Hypha SDK, and carries its upstream tests. Ports
build against an installed SDK only, pinned to the Hypha commit in [`HYPHA_COMMIT`](HYPHA_COMMIT).

| Port | Upstream |
|---|---|
| `amcl` | [ros-planning/navigation](https://github.com/ros-planning/navigation) |
| `arena_camera` | [lucidvisionlabs/arena_camera_ros](https://github.com/lucidvisionlabs/arena_camera_ros) |
| `autoware_image_transport_decompressor` | [autowarefoundation/autoware_universe](https://github.com/autowarefoundation/autoware_universe) |
| `autoware_voxel_downsample` | [autowarefoundation/autoware_core](https://github.com/autowarefoundation/autoware_core) |
| `diagnostic_aggregator` | [ros/diagnostics](https://github.com/ros/diagnostics) |
| `hesai_lidar` | [HesaiTechnology/HesaiLidar_ROS_2.0](https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0) |
| `image_proc` | [ros-perception/image_pipeline](https://github.com/ros-perception/image_pipeline): `rectify`, `resize`; [ros-perception/vision_opencv](https://github.com/ros-perception/vision_opencv): `image_geometry` |
| `imu_filter_madgwick` | [CCNYRoboticsLab/imu_tools](https://github.com/CCNYRoboticsLab/imu_tools) |
| `livox_hap` | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) |
| `map_server` | [ros-planning/navigation](https://github.com/ros-planning/navigation) |
| `move_base` | [ros-planning/navigation](https://github.com/ros-planning/navigation): `move_base`, `costmap_2d`, `navfn`, `base_local_planner`, `voxel_grid`, the two recovery behaviors; [ros/angles](https://github.com/ros/angles) |
| `mrs_controllers` | [ctu-mrs/mrs_uav_controllers](https://github.com/ctu-mrs/mrs_uav_controllers) |
| `mrs_trackers` | [ctu-mrs/mrs_uav_trackers](https://github.com/ctu-mrs/mrs_uav_trackers) |
| `nav2d_sim` | none: the plant of the 2D navigation stack, written here (`ports/nav2d_sim/UPSTREAM.md`) |
| `nmea_comms` | [ros-drivers/nmea_comms](https://github.com/ros-drivers/nmea_comms) |
| `robot_localization` | [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization) |
| `robot_state_publisher` | [ros/robot_state_publisher](https://github.com/ros/robot_state_publisher) |
| `safety_watchdog` | none: a supervisor of node health that locks `twist_mux`, written here (`ports/safety_watchdog/UPSTREAM.md`) |
| `twist_mux` | [ros-teleop/twist_mux](https://github.com/ros-teleop/twist_mux) |
| `ur5e_demo` | none: [MuJoCo](https://github.com/google-deepmind/mujoco), [Ruckig](https://github.com/pantor/ruckig), [KDL](https://github.com/orocos/orocos_kinematics_dynamics) and the UR5e of [mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) (`ports/ur5e_demo/UPSTREAM.md`) |
| `velodyne_driver` | [ros-drivers/velodyne](https://github.com/ros-drivers/velodyne) |
| `hello_cycle` | none: the smallest port, the template for new ones |
| `hypha_companions` | not a port: the library the ports share (TF, `DiagnosticUpdater`, camera calibration, `Handover`, the worker sleep, ROS 1's `sensor_msgs` helpers), which Hypha shipped until Hypha #550 (`ports/hypha_companions/UPSTREAM.md`) |

`ports/<port>/UPSTREAM.md` records the upstream commit, the files taken and their licence.

## Systems

A system is nodes of the ports run together, with a recorded run that replays into each node as a regression
test. `./build.sh <system>` builds it and the ports its launch runs (`systems/<system>/ports`); `./test.sh <system>`
also runs its tests.

| System | What |
|---|---|
| [`nav2d`](systems/nav2d/README.md) | the 2D navigation stack in closed loop: `nav2d_sim`, `robot_state_publisher`, `robot_localization`, `map_server`, `amcl`, `move_base`, `twist_mux` locked by `safety_watchdog`, `diagnostic_aggregator`, and a mission that sends two goals |

## How to do X: look at Y

| To do | Look at |
|---|---|
| The smallest cycle node, a rate and a gain | `hello_cycle` |
| A cycle that steps on the samples of its inputs, not at a rate | `twist_mux`, `imu_filter_madgwick`, `robot_state_publisher` |
| A fallback step when a trigger is silent, with the input `advisory` | `robot_state_publisher` (`joint_states`: the fixed joints with no robot to move) |
| Following the `~/state` of named nodes, by a literal input each | `safety_watchdog` |
| Reading the node registry (`raw_api.h`, `listNodes`) inside a step | `safety_watchdog` |
| A lock that fails safe (an expired lock is a locked one) and a supervisor that publishes it | `safety_watchdog`, `twist_mux` (`[ports.inputs.safety]`) |
| A test that runs the installed binary as a process beside nodes in the test process | `safety_watchdog` (`test_safety_watchdog_bus.cpp`) |
| A latched output for a late subscriber | `robot_state_publisher` (`/tf_static`), `map_server` (`/map`) |
| Publishing TF, static and dynamic, from a cycle | `robot_state_publisher` |
| Bounding the pool of a message that varies in size (`maxPayloadDynamic`) | `robot_state_publisher` (`/tf`) |
| Reading a robot model, a file named in the parameter file | `robot_state_publisher` (`urdf_file`, `UrdfModel`) |
| Services answered by a node | `map_server`, `arena_camera`, `move_base` (`make_plan`, `clear_costmaps`) |
| An action (goal, cancel, feedback, result) on topics, one goal at a time, preempted by the next | `move_base` (`/move_base_simple/goal`, `/move_base/cancel`, `/move_base/status`) |
| A blocking behavior (a recovery) as a state that returns, a command a step | `move_base` (`RotateRecovery`) |
| A plugin chain from the parameter file (layers by name, in order) and an input for each source named there | `move_base` (`Costmap2DRos`, the `observation_sources`) |
| A large message of one publisher (`imageQos`, `maxPayloadDynamic`) | `move_base` (the plans and the grids) |
| Services answered by a node | `map_server`, `arena_camera` |
| Services as request and reply topics, answered and called inside a cycle (`ports/request_reply`) | `request_reply`, `amcl` |
| Looking up TF at the stamp of a message, and waiting for it (`Transforms`) | `amcl` |
| A seeded particle filter, so that a run repeats | `amcl` (`random_seed`) |
| Standard-deviation diagnostics (`DiagnosticUpdater`) from a cycle | `amcl` |
| A system library in a port (a `Dockerfile` beside the `CMakeLists.txt`) | `map_server`, `robot_state_publisher` |
| A test of the step, of the node on the bus, and of the logic alone | `twist_mux`, `robot_state_publisher` |
| A physics engine (MuJoCo) behind a cycle that drives `/clock` at 1 kHz | `ur5e_demo` (`ur5e_sim`) |
| Online trajectories (Ruckig) and inverse kinematics (KDL) in a triggered cycle | `ur5e_demo` (`ur5e_control`) |
| A test with the node as its own process and the other side a cycle on simulated time | `ur5e_demo` (`test_ur5e_closed_loop.cpp`) |
| Services answered in the step (`request_reply::Server`), a lock input that halts a cycle, a trail as `nav_msgs/Path`, and diagnostics, in a 1 kHz cycle | `ur5e_demo` (`ur5e_control`), `systems/arm6dof` |
| A `McapReplay` regression test of a closed loop: each node on the recorded inputs, its output against the recording | `ur5e_demo` (`test_ur5e_replay.cpp`, `launch/record.sh`) |
| Libraries built from pinned source (`FetchContent`) beside a system one (pkg-config), and a model fetched by `scripts/fetch-vendor.sh` | `ur5e_demo` |
| Several nodes under `hypha launch`, with a Foxglove layout | `ur5e_demo` (`launch/`) |
| Ten nodes under `hypha launch`, in a bus domain of their own, started in order, on simulated time | `systems/nav2d` (`launch/nav2d.toml`, `launch.sh`) |
| A node's file made of the port's shipped file and what a system changes (`include`) | `systems/nav2d/config/` |
| Recording a closed-loop run with `hypha record` (the recorder first, named topics, stopped by the run) | `systems/nav2d/launch/record.sh` |
| Replaying a recorded run into one node with `McapReplay`, and comparing its outputs with the recorded ones | `systems/nav2d/test/` |
| Replaying TF (`/tf`, `/tf_static`) into a `Transforms` port | `systems/nav2d/test/replay_support.h` (`RecordedTransforms`) |
| A node that drives a mission: goals sent until accepted, done and failed outputs | `systems/nav2d` (`nav2d_mission`) |
| A stand-in for a node that cannot be built on a machine, with the same topic | `systems/nav2d` (`nav2d_map` for `map_server`) |
| A system project that builds the libraries of several ports (a directory for each `find_package(hypha)`) | `systems/nav2d/CMakeLists.txt` |

## A UR5e in Foxglove

`ports/ur5e_demo`: a UR5e in MuJoCo at 1 kHz (`ur5e_sim`, which drives `/clock`), a controller that
visits Cartesian waypoints (`ur5e_control`: KDL inverse kinematics, Ruckig jerk-limited
trajectories), and `robot_state_publisher` for the TF of the arm. Two small nodes, three libraries,
no Gazebo or MoveIt.

```sh
scripts/fetch-vendor.sh                    # the UR5e model of mujoco_menagerie
./build.sh robot_state_publisher ur5e_demo # its TF; ur5e_demo builds MuJoCo and Ruckig from source the first time
ports/ur5e_demo/launch/launch.sh up        # needs tmux; `down` stops it
```

Open Foxglove Studio, connect to `ws://localhost:8765` and import
`ports/ur5e_demo/launch/foxglove_layout.json`: the arm in 3D from `/robot_description` and `/tf`,
with the pose it moves to (`/target_pose`) and the one MuJoCo says the tool is at (`/tcp_pose`), and the
joint positions and trajectory velocities as plots. The waypoints are in
`ports/ur5e_demo/config/ur5e_control.toml`; a `geometry_msgs/PoseStamped` on `/goal` (in
`base_link`, the tool pointing down) sends the arm there at once, from wherever it is, and the waypoints
go on after 2 s. The meshes are `file://` paths: Foxglove must run on the same machine.

## Build and test

Everything runs in Hypha's builder image, the same environment as Hypha's own CI, with the system
libraries the ports share (Eigen, Boost, PCL, OpenCV and others; `docker/Dockerfile`) added on top
by `scripts/builder-image.sh` on first use. It needs Docker and a Hypha checkout next to this one
(`../Hypha`, or `HYPHA_CHECKOUT`) that contains `HYPHA_COMMIT`:

```sh
(cd ../Hypha && docker/build.sh builder)   # once per builder definition
scripts/test-all.sh                        # every port: build, then ctest
scripts/test-all.sh twist_mux              # one port
```

The first run builds the SDK into the Docker volume `hypha-playground-sdk`; later runs reuse it.
`scripts/fetch-vendor.sh` fetches the vendor SDKs that `hesai_lidar` and `livox_hap` build from.

To build natively instead, install the SDK into `.sdk/` and use the scripts at the root. Each builds into
`build/<name>`, every port and system when none is named, and keeps going past a failure:

```sh
scripts/install-hypha.sh ../Hypha          # the checkout must be at HYPHA_COMMIT
./build.sh                                 # everything; run it again after a HYPHA_COMMIT bump
./build.sh autoware                        # a system: the ports its launch runs, then the system
./test.sh twist_mux                        # builds, then ctest in build/twist_mux
./test.sh autoware                         # builds, then the system's tests (ctest -L autoware)
```

## Compare with ROS 1

```sh
scripts/compare-ros.sh twist_mux           # also imu_filter_madgwick, robot_localization
```

Runs the released ROS Noetic node and the Hypha port on the same synthetic input, each in a
container on the same CPUs, and writes `build/compare/<port>/report.md`: whether the outputs agree,
output rate, latency, CPU and memory. The per-port inputs and probes are in `compare/<port>/`.

## What Hypha costs in a system

```sh
perf/profile.sh nav2d build/perf/nav2d      # where each node's CPU goes: Hypha, its SDK headers, the application
B_ENV='WRAP_ENV=DYLD_LIBRARY_PATH=…' perf/ab.sh nav2d 3 build/perf/ab      # did a change of Hypha make it cheaper
```

Runs a system outside the lockstep and measures each node's instructions, CPU, heap allocations and copies, and how
much of them is Hypha's (macOS for now). [`perf/README.md`](perf/README.md) says how to build for it, what each script
gives, and the traps; Hypha #357 holds the first results.

## A port

```
ports/<port>/
  CMakeLists.txt    find_package(hypha CONFIG REQUIRED), nothing from the Hypha source tree
  src/ inc/         the node; topics and parameters come from config/, never from code
  config/           TOML parameters
  test/             the upstream tests, re-expressed against Hypha
  UPSTREAM.md       provenance and licence
```

Each port keeps the licence of its upstream code.
