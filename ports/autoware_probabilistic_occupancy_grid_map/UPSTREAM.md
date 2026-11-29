# Upstream: autoware_probabilistic_occupancy_grid_map

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `perception/autoware_probabilistic_occupancy_grid_map` (the `pointcloud_based_occupancy_grid_map` with the fixed blind spot grid map and the binary Bayes filter) |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package.

**The pointcloud based node of this upstream has no CPU path.** Its grid map of a frame (`OccupancyGridMapFixedBlindSpot::updateWithPointCloud`)
exists only as CUDA kernels (`lib/costmap_2d/occupancy_grid_map_fixed_kernel.cu`, `lib/utils/utils_kernel.cu`), launched on a stream, and the node
builds only when CUDA is found. The kernels are small and each thread works on one point or one cell, so this port runs them on the host: each kernel
body is a function of one index, and its launch is a loop over the indices (edit 1). There is no CUDA here to compare against: the tests are grids
worked out by hand from the kernels.

## Licence (as fact)

`LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0 (the package's `package.xml` says the same). The
files that come from the `costmap_2d` of the ROS navigation stack (`occupancy_grid_map_base.cpp`, `utils_kernel.cpp`) keep their Willow Garage BSD
header. `third_party/autoware_utils_math/LICENSE` is that of `autoware_utils` (Apache 2.0).

## Files taken from upstream

Every edited line (or the place of a removed block) is marked by a `// hypha port:` comment; the numbers are the changed lines of `diff` with the
upstream file, comments included. The `.cu` files are the sources of the host files that stand for them.

| File (upstream path in `perception/autoware_probabilistic_occupancy_grid_map/`) | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `src/autoware/probabilistic_occupancy_grid_map/cost_value/cost_value.hpp` (`include/autoware/...`) | 0 | `eda9c3f1` | |
| `.../costmap_2d/occupancy_grid_map_base.hpp` | 53 | `695a2bac` | 1, 3 |
| `.../costmap_2d/occupancy_grid_map_fixed.hpp` | 15 | `68afe4f1` | 1 |
| `.../costmap_2d/occupancy_grid_map_fixed_kernel.hpp` | 11 | `32625241` | 1 |
| `.../updater/ogm_updater_interface.hpp` | 10 | `97a317f2` | 1 |
| `.../updater/binary_bayes_filter_updater.hpp` | 12 | `30a35b5e` | 1 |
| `.../utils/utils.hpp` | 51 | `607ad869` | 2 |
| `.../utils/utils_kernel.hpp` | 22 | `78377797` | 1, 4 |
| `.../utils/host_pointcloud.hpp` (`utils/cuda_pointcloud.hpp`) | 57 | `db92ac65` | 1 |
| `src/occupancy_grid_map_base.cpp` (`lib/costmap_2d/`) | 128 | `f7d9e6dd` | 1 |
| `src/occupancy_grid_map_fixed.cpp` (`lib/costmap_2d/`) | 103 | `20a9cc33` | 1 |
| `src/occupancy_grid_map_fixed_kernel.cpp` (`lib/costmap_2d/occupancy_grid_map_fixed_kernel.cu`) | 150 | `4b34f378` | 1, 4 |
| `src/binary_bayes_filter_updater.cpp` (`lib/updater/`) | 58 | `7510b422` | 1 |
| `src/utils.cpp` (`lib/utils/`) | 161 | `24842ac8` | 2 |
| `src/utils_kernel.cpp` (`lib/utils/utils_kernel.cu`) | 111 | `d663aacc` | 1, 4 |
| `test/test_cost_value.cpp` (`test/cost_value_test.cpp`) | 0 | `9a548266` | |

`third_party/autoware_utils_math/` (`constants.hpp` `23fc1bf5`, `unit_conversion.hpp` `de11b388`) are the files of `autoware_utils` 1.11.0 as they
are, the ones of `autoware_ground_filter`.

## Edits

1. **No CUDA** (`USE_CUDA` is not defined, the kernels run on the host):
   - `use_cuda` is not a parameter of the constructors of the grid maps and the updater (upstream: the CPU branch of the base class, with `use_cuda` false,
     is the one that stays; the branches of `use_cuda` true, the device memory, the stream, `isCudaEnabled()` and the copies to the host are removed).
   - `CudaPointCloud2` (the cloud copied to the device) is `HostPointCloud2`: the header and layout of the message, and a copy of its data that the
     transform of the height filter changes in place, as upstream changes the copy on the device. `updateWithPointCloud` takes it.
   - The three kernels of the fixed blind spot (`prepareTensor`, `fillEmptySpace`, `fillUnknownSpace`, `fillObstacles`) and the device functions of the
     ray tracing (`raytrace`, `raytraceLine`, `bresenham2D`, `worldToMap`, `setCellValue`) keep their bodies; a kernel is a function of one index (the
     thread index is a parameter, `if (idx >= n) return;` is the bound of the loop) and its launch a loop in order. `atomicMin` is a `std::min` of the
     element (a minimum does not depend on the order of the threads); `__float_as_uint`, `__uint_as_float` are `std::bit_cast`; `abs`, `sqrt`,
     `atan2`, `min` are the `std` ones. `fillObstaclesKernel` reads the bin of the point, not the next obstacle's, to get `next_obs_range`: as upstream
     does (the test at the end of it is then about the point and itself: it traces a line from the point to itself, the cell of the obstacle).
   - `transformPointCloudKernel` is `transformPointCloud` (one point after the other). The kernels of `copyMapRegion`, the log-odds updater, the
     projective grid map and the binary Bayes filter (`applyBBFKernel`) are not taken: the CPU branches that upstream has for the updater and the
     origin move are used.
2. **No ROS in the utils**: `utils::transformPointcloud(Async)`, `cropPointcloudByHeight` and `getPose` (tf2 and pcl_ros) are gone, the node transforms with the
   `Transforms` port of the cycle; `getTransformMatrix` and `getInversePose` do with Eigen what `tf2::transformToEigen` and `tf2::Transform::inverse`
   do (the same matrices).
3. `autoware_utils::deg2rad` is `autoware_utils_math::deg2rad` (the package of `autoware_utils` that has it).
4. **The cell of a point that no `int` holds** (`worldToMap`, and the range bin of `prepareTensor`): the cell is compared as a float before it is
   converted. The conversion of a float that is NaN or far outside is undefined on the host; on the GPU the hardware defines it. In range the result is
   the same; out of it the point is outside the map, as the GPU's conversion leaves it. A point with a coordinate that is not finite never gets
   there (`prepareTensor` refuses it, as upstream does).

## Stand-ins (`inc/`)

What upstream takes from ROS packages, for the core to compile as it is (written for the port, not taken from the packages):

| Header | What it gives |
|---|---|
| `rclcpp/rclcpp.hpp` ... | `ports/rclcpp_stand_in/`, shared by the ports: the clock, the logger, the `RCLCPP_*` macros |
| `nav2_costmap_2d/costmap_2d.hpp` | `Costmap2D`: a grid of bytes with a resolution and an origin, `getSizeInMetersX/Y`, `mapToWorld`, `copyMapRegion`, `resetMaps`, as Nav2's |
| `rclcpp/node_interfaces/node_parameters_interface.hpp` | `NodeParametersInterface::declare_parameter`, which the core calls with a name and a type: the node gives it the function that answers (the TOML file); `rclcpp::ParameterValue` |
| `sensor_msgs/msg/*.hpp`, `nav_msgs/msg/*.hpp`, `geometry_msgs/msg/*.hpp` ... | the ROS 2 names of the SDK's messages (`ports/ros2_names/`) |

## The node (`src/pointcloud_based_occupancy_grid_map_node.cpp`, `inc/autoware_probabilistic_occupancy_grid_map/`)

Written for the port, as a triggered cycle, from `src/pointcloud_based_occupancy_grid_map/pointcloud_based_occupancy_grid_map_node.{hpp,cpp}`:

- the two subscriptions are `Arrivals` of views (a cloud is read where it arrived, and copied once, as upstream copies it to the device); the obstacle
  cloud is the trigger, and the clouds of a step are taken in the order of their stamps, a pair being the latest raw and obstacle cloud of one stamp;
- the transforms (the clouds into `base_link`, the poses of `base_link`, the grid map origin and the scan origin in the map) are lookups of the
  `Transforms` port at the stamp of the raw cloud. They never wait: upstream waited 0.5 s for a transform, and dropped the pair when it did not come;
  so does this node, at once (and counts it, `pairsDropped`);
- the parameters are the TOML file (`config/autoware_probabilistic_occupancy_grid_map.toml`) with the upstream names and values (the two yaml files
  of the package); a value out of its range, an unread key, or `grid_map_type: OccupancyGridMapProjectiveBlindSpot` is refused with exit 78;
- a cloud that does not have x, y, z as `float32` at the start of its points, or whose data is shorter than its size, drops the pair (the kernels read
  floats at the offsets 0, 4, 8 of a point: upstream trusts it);
- the diagnostics are `hypha::DiagnosticUpdater` once a second (upstream published one for each grid), with the same levels from the processing time;
  the three debug topics are those of upstream's debug publisher (the processing time is measured on the steady clock, the latency on the time of the step);
- the grid's cells are translated into a loan of the output (Hypha #339), where they are sent, not into a message that the send copies again;
  when the output has no slot free, into a message;
- `max_queue_size`, `grid_max_bytes` and `tf_topic` are added (the depth of the inputs, the bound of the output, the topic of the dynamic transforms).

## Not taken

The projective grid map (`OccupancyGridMapProjectiveBlindSpot`, its CUDA kernel: the configuration is refused), the laserscan based node, the
synchronized grid map fusion node (with its fusion policy and the log-odds updater), `publish_processing_time_detail` (the time keeper), the
parameters that the node does not read (`downsample_input_pointcloud`, `downsample_voxel_size`, `filter_obstacle_pointcloud_by_raw_pointcloud`), the
launch files, the python launch tests and the other unit tests (`test_utils.cpp` tests `utils::transformPointcloud`, which is not taken; `fusion_policy_test.cpp` the fusion).

## Tests

| File | Source |
|---|---|
| `test/test_cost_value.cpp` | upstream's, as it is |
| `test/test_occupancy_grid_map.cpp` | the grid map of a frame and the filter on 20 x 20 cells worked out by hand from the kernels: a ray is free and its end is where the raw point is, the obstacle lethal, the cells between it and the next raw point (farther than the margin) unknown, two obstacles linked, the poses of the robot and of the scan origin (translation and a quarter turn), the height limits, points that are not finite or far outside, the update of the filter (242, 51, 128 of 255 from the unknown; 254 and 15 the second time) and the move of its origin |
| `test/test_occupancy_grid_step.cpp` | the node through `StepHarness` with the shipped parameter file and with the single frame mode: the grid in the map centred on the vehicle and aligned to the cells, the pairs (the raw cloud a step before the obstacle cloud, a stamp that does not match, two pairs in a step), a missing transform, a sensor frame, the height filter, the grid that stays in the world when the vehicle moves, a cloud that is not xyz, an empty pair |
| `test/startup_exit_code.cmake` | the process refuses a missing, ill-typed, out-of-range, unread or malformed parameter file, the projective grid map and a grid that is too large with exit 78 and a second argument with exit 2; with the shipped file it runs |
