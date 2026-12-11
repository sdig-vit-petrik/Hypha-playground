# Upstream: the ROS 2 side of the Autoware comparison (`compare/autoware/ros2/`)

The image `hypha-playground-ros2-autoware:<hash>` (built by `compare/autoware/build-ros2.sh`) holds the original Autoware nodes of the
packages the ports under `ports/autoware_*` are taken from, built for ROS 2 Humble (arm64) from the same upstream commits, and two adapters.
Nothing of Autoware is edited, patched or copied into the tree: `autoware.repos` names every source by its commit and `vcs import --shallow` fetches it.

## Sources (`ros2/autoware.repos`)

| Repository | Commit | Where the ports have it |
|---|---|---|
| `autoware_core` (tag 1.10.0) | `384bcd47e6d2fd21e5954a915153aa5303b34a53` | `ports/autoware_{crop_box_filter,ground_filter,map_projection_loader,gnss_poser,gyro_odometer,ekf_localizer}/UPSTREAM.md` |
| `autoware_universe` (tag 0.53.2) | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` | `ports/autoware_{euclidean_cluster,shape_estimation,detected_object_feature_remover,multi_object_tracker}/UPSTREAM.md` |
| `applanix` (`main`) | `6689c1ba2796b2c6cc77a6e9c5dd1c1507d8f862` | `ports/applanix_driver/UPSTREAM.md` |
| `autoware_utils` | `9cb6f102ab4fce01a1ba1b847c9a57e822184268` | `scripts/fetch-vendor.sh` |
| `autoware_msgs` | `bb8e7bf5d97168663e0e7b357929e4fcdbd3a967` | `scripts/fetch-vendor.sh` |
| `autoware_internal_msgs` | `4144effa727d194554ad78d343683201bbbbc427` | `scripts/fetch-vendor.sh` |
| `autoware_lanelet2_extension` | `b1df9ed04d361562b08b1a0ac33451c2031b8f8c` | `scripts/fetch-vendor.sh` |
| `tier4_autoware_msgs` (`1.0.0-alpha`) | `ed0b9e86ff72598178c9030ec1b52515ef98d69a` | `ports/autoware_euclidean_cluster/UPSTREAM.md` |
| `muSSP` | `c79e98fd5e658f4f90c06d93472faa977bc873b9` | `ports/autoware_multi_object_tracker/UPSTREAM.md` (the version `build_depends_stable.repos` of `autoware_universe` pins) |
| `autoware_cuda` (tag 1.0.0) | `ee709ac98b4e5d6105288d7ace9062281d52dfb7` | not in the ports: `autoware_shape_estimation` lists its packages as dependencies; the version of `build_depends_stable.repos` |
| `autoware_cmake` (tag 1.4.0) | `7796130d9fe9e45d8ec5e24815db9364dc4300f0` (lightweight tag, `git ls-remote`) | not named by a port (CMake macros only); the last tag before the `autoware_core` commit (2026-09-30) |
| `autoware_adapi_msgs` (tag 1.9.2) | `35a7aeb97dfbbbc363c49fc032ded0c8ba172e24` (lightweight tag, `git ls-remote`) | not named by a port (the interface of `autoware_component_interface_specs`, which `autoware_map_projection_loader` builds against) |

Not from the sources: Humble's own packages (`rosdep`: PCL, Lanelet2, GeographicLib, `diagnostic_updater`, `geographic_msgs`, `unique_identifier_msgs`,
`tensorrt_cmake_module`, ...), as the build of the packages needs them; the ports carry the equivalents of those (`third_party/`, `ports/unique_identifier_msgs`).
`rosdep install` runs for the closure of the ten packages only (`colcon list --packages-up-to`), 58 packages of the workspace.

Build: `colcon build --packages-up-to <the ten packages and applanix_msgs> --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`, bounded by
`MAKEFLAGS=-j4` and `--parallel-workers 2`. The tests of the packages are not built (`BUILD_TESTING=OFF`). `autoware_shape_estimation` builds without CUDA and
TensorRT (its CMake leaves `tensorrt_shape_estimator` out), as in `autoware_universe`'s CPU-only build; the ports do the same.
The RMW of the image is `rmw_cyclonedds_cpp` (`RMW_IMPLEMENTATION`).

One edit of the workspace, not of a file of upstream: the `applanix` repository carries its own copy of the package `autoware_sensing_msgs`, which the
workspace has from `autoware_msgs` too (the same files, per `ports/applanix_driver/UPSTREAM.md`); colcon refuses two packages of one name, so the Dockerfile
puts a `COLCON_IGNORE` into the applanix copy.

## The adapters (`ros2/src/compare_adapters/`)

The two nodes of the stack that are not Autoware's. Neither is a port of an upstream node; each is the ROS 2 form of what the Hypha side runs.

### `lvx_replay_node` (component `compare_adapters::LvxReplayNode`, node name `lvx_client`)

The lvx_client of the Applanix driver on the GSOF records of a bag: what `ports/applanix_driver/src/lvx_client_replay_node.cpp` does on Hypha, in rclcpp.
It subscribes to the records as the driver published them (`/lvx_client/gsof/ins_solution_49`, `.../ins_solution_rms_50`, `applanix_msgs`) and runs, for each
GSOF 49, the callbacks upstream's `LvxClientRos` registers for it, in their order (save; fix, odometry, IMU; the record again; the orientation of Autoware; the
twist), with upstream's conversions. Its parameters are upstream's names with the defaults of `systems/autoware/config/lvx_client.toml`:
`child_frame` `gnss_ins_link`, `publish_gsof_msgs` false, `publish_tf` false, `time_source` `now`, the topics `/applanix/lvx_client/gnss/fix`,
`/applanix/lvx_client/autoware_orientation`, `/applanix/lvx_client/twist_with_covariance`. The odometry and the IMU message are computed and not published, as the
Hypha config turns those outputs off with an empty topic (`odom_topic`, `imu_topic`, `gsof_49_topic`, ... are parameters, empty means off). The services
`/lvx_client/set_origin` and `/lvx_client/reset_origin` are upstream's.

Compiled from, with no copy of the sources in the tree:

| Source | From | SHA-256 |
|---|---|---|
| `applanix_driver/{include,src}`: the GSOF types and parsers, `status.cpp`, `conversions.cpp` | the `applanix` repository of the workspace (commit above) | those of `ports/applanix_driver/` are the same bytes (checked with `cmp`), but `include/applanix_driver/utils/byteswap.h` (the macOS edit of the port) |
| `gsof_from_ros.hpp` | `ports/applanix_driver/src/`, staged into the build context by `build-ros2.sh` (the hashes are informational: they track the port and change with it) | `f5fa5c16d8f3eda9a2ed873963753f38f37bc2c71e333bff442256a6b6b22691` |
| `gsof_from_ros.cpp` | the same | `87f88e137f2d8698342ece8d23c4b62953e944d7f7f424fd9f6d8f3077c9bb01` |

Differences from the Hypha node that the framework makes: `time_source = now` is the clock of the node (`use_sim_time` makes it the clock of the bag), the
inputs have the QoS `QoS(100).reliable()` (Hypha's per-step queues lose no record) and the outputs depth 10 (upstream's `advertise`). A reliable subscription needs the bag player to offer reliable QoS for the GSOF topics (rosbag2's player offers the recorded QoS, normally reliable); Task 2 checks it. `std::optional<GeographicLib::UTMUPS> utm_` is upstream's
member, never set and dereferenced for `toOdometry`, as upstream's and the port's (their bug, `ports/applanix_driver/UPSTREAM.md`).

### `isuzu_initializer_node` (component `compare_adapters::IsuzuInitializerNode`, node name `isuzu_initializer`)

`systems/autoware/app` in rclcpp: the first pose of the GNSS poser (`/sensing/gnss/pose_with_covariance`) is sent once as the `/initialpose` of the EKF; the EKF is
then activated through its `trigger_node_srv` service (`/localization/pose_twist_fusion_filter/trigger_node_srv`, `std_srvs/SetBool`), as Autoware's pose
initializer does. A call that fails, or has no reply within 1 s, is made again at the next pose; one call is in flight at a time. The topics and the
service are those of `systems/autoware/config/isuzu_initializer.toml`.

Differences from the Hypha node that the framework makes: the request and reply topics of Hypha are a real service here; a sample published before the EKF's
subscription is discovered is lost in DDS (not on Hypha's topics), so `wait_for_subscriber` (default true) holds the first pose until `/initialpose` has a
subscriber, and a call is held until the service is discovered (`service_is_ready`); both only delay.
