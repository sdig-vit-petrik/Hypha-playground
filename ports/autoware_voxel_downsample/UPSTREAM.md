# Upstream: autoware_downsample_filters (voxel grid filter)

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_core |
| Tag | `1.10.0` |
| Commit | `384bcd47e6d2fd21e5954a915153aa5303b34a53` (384bcd4) |
| Package | `sensing/autoware_downsample_filters`, the voxel grid filter only |
| Source | `examples/autoware/upstream/autoware_core/` in the Hypha worktree `playground-integration` (read-only; vendor record `vendor.toml` there) |

Node in scope: `src/voxel_grid_downsample_filter/voxel_grid_downsample_filter_node.{hpp,cpp}`,
replaced by `src/voxel_grid_downsample_node.cpp` and `inc/autoware_voxel_downsample/voxel_grid_downsample_node.h`.

## Licence (as fact)

- `LICENSE` at the root of `autoware_core`: Apache License, Version 2.0. Its SHA-256 matches
  `vendor.toml` (`c71d239d...`). `NOTICE` is not copied.
- File headers of the taken files: "Licensed under the Apache License, Version 2.0", "Copyright 2026
  TIER IV, Inc." (`voxel_grid_downsample_filter.{hpp,cpp}`, the test) and "Copyright 2023 TIER IV, Inc."
  (`faster_voxel_grid_downsample_filter.{hpp,cpp}`). The headers agree with the licence file.

## Files taken from upstream

The core and its test, copied byte for byte. Each SHA-256 equals the value in `vendor.toml`
(section `[files]`), checked with `shasum -a 256`. The edits listed below are the only changes.

| Upstream file (under `sensing/autoware_downsample_filters/`) | Port file |
|---|---|
| `src/voxel_grid_downsample_filter/voxel_grid_downsample_filter.hpp` | same path |
| `src/voxel_grid_downsample_filter/voxel_grid_downsample_filter.cpp` | same path |
| `src/voxel_grid_downsample_filter/faster_voxel_grid_downsample_filter.hpp` | same path (edits 3) |
| `src/voxel_grid_downsample_filter/faster_voxel_grid_downsample_filter.cpp` | same path |
| `test/test_voxel_grid_downsample_filter.cpp` | `test/test_voxel_grid_downsample_filter.cpp`, unchanged (6 tests) |

`upstream_lines` in `METRICS` counts the core (424 lines) and the node (141 lines: `.hpp` 68, `.cpp` 73).

## Edits to the copied core (every edited line is preceded by a `// hypha port:` comment)

Upstream line numbers are those of the `.hpp` and `.cpp` in `sensing/autoware_downsample_filters/`.

1. `tl::expected` is `std::expected` (C++23, which the port builds with). `tl_expected` is not
   installed and no copy is vendored; the Autoware shim that aliases `std::expected` is not used.
   - `voxel_grid_downsample_filter.hpp:20`: `#include <tl_expected/expected.hpp>` becomes `#include <expected>`.
   - `voxel_grid_downsample_filter.hpp:44`: `tl::expected<...> filter(...)` becomes `std::expected<...>`.
   - `voxel_grid_downsample_filter.cpp:48`: the return type of `filter()`.
   - `voxel_grid_downsample_filter.cpp:58, 67, 70, 75, 86`: `tl::unexpected(...)` becomes `std::unexpected(...)`.
   The test file is unchanged; `std::expected` has the same `has_value`, `value` and `error` names.
2. PCL is not a dependency of the port: `faster_voxel_grid_downsample_filter.hpp` includes
   `<Eigen/Core>` instead of `<pcl/filters/voxel_grid.h>` and `<pcl_conversions/pcl_conversions.h>`
   (the filter uses only Eigen types; `pcl_conversions` is a ROS package that is not installed).
   `<sensor_msgs/msg/point_cloud2.h>` becomes `<sensor_msgs/msg/point_cloud2.hpp>`. This is the first
   hunk of `examples/autoware/upstream/patches/autoware_downsample_filters.patch`, applied with
   `patch -p1` to the port's copy; its comments are the patch's.
3. Not applied: the patch's second hunk (`voxel_grid_downsample_filter_node.hpp`: `PCL_MAKE_ALIGNED_OPERATOR_NEW`
   to `EIGEN_MAKE_ALIGNED_OPERATOR_NEW`). The node is not copied, and the port's node holds no
   Eigen-aligned member.

Edits 1 and 2 change 11 lines of logic files (`METRICS` `logic_changed`), all of them names and
includes; no statement changes.

## Vendored from another upstream: the PointCloud2 iterator

The core reads and writes fields through the ROS 2 `sensor_msgs` iterators
(`sensor_msgs::PointCloud2ConstIterator`, `PointCloud2Iterator`, `PointCloud2Modifier`). The Hypha SDK
ships no PointCloud2 field accessor (Hypha issue #242, open). The port carries the header meanwhile,
copied unchanged into `third_party/sensor_msgs/` (the include root of the core's build).

| | |
|---|---|
| URL | https://github.com/ros2/common_interfaces.git |
| Branch | `jazzy` |
| Commit | `a941f14bb318d8d904505ed935ccbb97f24a70a4` |
| Files | `sensor_msgs/include/sensor_msgs/point_cloud2_iterator.hpp`, `sensor_msgs/include/sensor_msgs/impl/point_cloud2_iterator.hpp` |
| Copies | `third_party/sensor_msgs/include/sensor_msgs/point_cloud2_iterator.hpp`, `.../impl/point_cloud2_iterator.hpp`, `third_party/sensor_msgs/LICENSE` |
| Source | `examples/autoware/upstream/common_interfaces/` (read-only; vendor record `vendor.toml` there) |

SHA-256 of each copy equals the value in the vendor record (`point_cloud2_iterator.hpp`
`d886e8d7...`, `impl/point_cloud2_iterator.hpp` `01c422b4...`, `LICENSE` `cfc7749b...`; the record maps
the root `LICENSE` to `sensor_msgs/LICENSE`).

Licence (as fact): the repository's `LICENSE` is Apache 2.0, and it is copied. The iterator's own file
header is the BSD 3-clause licence ("Copyright (c) 2013, Open Source Robotics Foundation, Inc.") and
it is kept intact. Both apply to the copied files; they agree in substance (permissive, notice kept).

The iterator includes `<sensor_msgs/msg/point_cloud2.hpp>`, which the port generates from the SDK's
`sensor_msgs` types with `hypha_generate_ros2_headers(voxel_ros2_headers PACKAGES sensor_msgs std_msgs)`
(the SDK's ROS 2 name route). The generated `sensor_msgs::msg::PointCloud2` is a namespace alias of
`sensor_msgs::PointCloud2`, the same type; nothing is copied between the two spellings.

## Files the port writes (not upstream)

- `inc/autoware_voxel_downsample/qos.h`: the service policy of the clouds, sized as hesai's cloud policy
  (publishers 1, subscribers 2, maxDepth 3); `QosOf<sensor_msgs::PointCloud2>`.
- `inc/autoware_voxel_downsample/voxel_grid_downsample_node.h`, `src/voxel_grid_downsample_node.cpp`:
  the triggered cycle node (the upstream node's parameters, `input` and `output` ports, the callback
  body `inputCallback`, the error path).
- `src/autoware_voxel_downsample.cpp`: `main`, one call of `hypha::runNode`.
- `config/autoware_voxel_downsample.toml`: the upstream parameters (`voxel_size_x/y/z` 1.5,
  `max_queue_size` 3), and the one added key `cloud_max_bytes` (the output's payload bound).
- `test/`: the step test, the bus test, the start-up refusal script, the test TOML, `voxel_fixtures.h`,
  the synthetic source `voxel_source.cpp`, `performance.sh` and `summary.py`.
