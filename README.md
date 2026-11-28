# Hypha playground

[![ports](https://github.com/sdig-vit-petrik/Hypha-playground/actions/workflows/ports.yml/badge.svg?branch=main)](https://github.com/sdig-vit-petrik/Hypha-playground/actions/workflows/ports.yml)

Real ROS 1 packages ported to [Hypha](https://github.com/sdig-vit-petrik/Hypha). Each port keeps
the upstream logic, replaces the ROS glue with the Hypha SDK, and carries its upstream tests. Ports
build against an installed SDK only, pinned to the Hypha commit in [`HYPHA_COMMIT`](HYPHA_COMMIT).

| Port | Upstream |
|---|---|
| `arena_camera` | [lucidvisionlabs/arena_camera_ros](https://github.com/lucidvisionlabs/arena_camera_ros) |
| `autoware_voxel_downsample` | [autowarefoundation/autoware_core](https://github.com/autowarefoundation/autoware_core) |
| `diagnostic_aggregator` | [ros/diagnostics](https://github.com/ros/diagnostics) |
| `hesai_lidar` | [HesaiTechnology/HesaiLidar_ROS_2.0](https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0) |
| `imu_filter_madgwick` | [CCNYRoboticsLab/imu_tools](https://github.com/CCNYRoboticsLab/imu_tools) |
| `livox_hap` | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) |
| `map_server` | [ros-planning/navigation](https://github.com/ros-planning/navigation) |
| `mrs_controllers` | [ctu-mrs/mrs_uav_controllers](https://github.com/ctu-mrs/mrs_uav_controllers) |
| `mrs_trackers` | [ctu-mrs/mrs_uav_trackers](https://github.com/ctu-mrs/mrs_uav_trackers) |
| `nav2d_sim` | none: the plant of the 2D navigation stack, written here (`ports/nav2d_sim/UPSTREAM.md`) |
| `nmea_comms` | [ros-drivers/nmea_comms](https://github.com/ros-drivers/nmea_comms) |
| `robot_localization` | [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization) |
| `twist_mux` | [ros-teleop/twist_mux](https://github.com/ros-teleop/twist_mux) |
| `velodyne_driver` | [ros-drivers/velodyne](https://github.com/ros-drivers/velodyne) |
| `hello_cycle` | none: the smallest port, the template for new ones |

`ports/<port>/UPSTREAM.md` records the upstream commit, the files taken and their licence.

## Build and test

Everything runs in Hypha's builder image, the same environment as Hypha's own CI. It needs Docker
and a Hypha checkout next to this one (`../Hypha`, or `HYPHA_CHECKOUT`) that contains `HYPHA_COMMIT`:

```sh
(cd ../Hypha && docker/build.sh builder)   # once per builder definition
scripts/test-all.sh                        # every port: build, then ctest
scripts/test-all.sh twist_mux              # one port
```

The first run builds the SDK into the Docker volume `hypha-playground-sdk`; later runs reuse it.
`scripts/fetch-vendor.sh` fetches the vendor SDKs that `hesai_lidar` and `livox_hap` build from.

To build natively instead, install the SDK into `.sdk/` and build one port:

```sh
scripts/install-hypha.sh ../Hypha          # the checkout must be at HYPHA_COMMIT
scripts/build.sh twist_mux                 # configure, build and ctest in build/twist_mux
```

## Compare with ROS 1

```sh
scripts/compare-ros.sh twist_mux           # also imu_filter_madgwick, robot_localization
```

Runs the released ROS Noetic node and the Hypha port on the same synthetic input, each in a
container on the same CPUs, and writes `build/compare/<port>/report.md`: whether the outputs agree,
output rate, latency, CPU and memory. The per-port inputs and probes are in `compare/<port>/`.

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
