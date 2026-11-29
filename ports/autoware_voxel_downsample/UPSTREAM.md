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
| `src/voxel_grid_downsample_filter/voxel_grid_downsample_filter.hpp` | same path (edits 4) |
| `src/voxel_grid_downsample_filter/voxel_grid_downsample_filter.cpp` | same path (edits 4) |
| `src/voxel_grid_downsample_filter/faster_voxel_grid_downsample_filter.hpp` | same path (edits 3, 4) |
| `src/voxel_grid_downsample_filter/faster_voxel_grid_downsample_filter.cpp` | same path (edits 4) |
| `test/test_voxel_grid_downsample_filter.cpp` | `test/test_voxel_grid_downsample_filter.cpp`, unchanged (6 tests) |

The port takes the core (424 lines) and the node (141 lines: `.hpp` 68, `.cpp` 73).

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

4. The input is read in place and the output written into a loan (Hypha #255):
   - `PointCloud2ConstPtr` is `hypha::ViewPtr<sensor_msgs::msg::PointCloud2>` in both headers and in
     `voxel_grid_downsample_filter.cpp`: a view of the received cloud, which `->`, `*` and the
     iterators read as the message; the upstream test's `make_shared<const PointCloud2>` converts to it.
     `find_field_index` takes the view. The three `output = *input;` of the failure paths become
     `output = hypha::toMessage(*input);`.
   - `VoxelGridDownsampleFilter::filter(input, output, data)` is the old body, writing into `output`, and
     `filter(input)` calls it with a message, as before. `FasterVoxelGridDownsampleFilter::filter` and
     `copy_centroids_to_output` take `data`: when it is given (the loan's bytes) the centroids are written
     there, at the offsets of the output's fields, instead of through `PointCloud2Iterator` into
     `output.data`, which stays empty; a buffer smaller than the filtered cloud is a refusal.

Edits 1 and 2 change 11 lines of logic files, all of them names and
includes; no statement changes. Edit 4 adds the `data` path (about 30 lines) beside the unchanged one.

## The PointCloud2 iterator: from the SDK

The core reads and writes fields through the ROS 2 `sensor_msgs` iterators
(`sensor_msgs::PointCloud2ConstIterator`, `PointCloud2Iterator`, `PointCloud2Modifier`). They come from
the installed SDK: `<sensor_msgs/point_cloud2_iterator.hpp>` is the SDK's forwarding header to the ROS 1
`<sensor_msgs/point_cloud2_iterator.h>`, which carries the same classes on the one `PointCloud2` type.
The core's build has no `third_party` include directory; the port carries no copy of the iterator.
This replaces the vendored copy of the ROS 2 `common_interfaces` header (Hypha pull request #269; the
SDK had no PointCloud2 iterator before it, issue #242). The vendored files were removed in this change:
`third_party/sensor_msgs/` (the two iterator headers and the Apache 2.0 `LICENSE` copy), which the core's
build no longer names. The former copy came from `https://github.com/ros2/common_interfaces.git`, branch
`jazzy`, commit `a941f14bb318d8d904505ed935ccbb97f24a70a4`, and is in the git history of this file.

The iterator includes `<sensor_msgs/msg/point_cloud2.hpp>`, which the port generates from the SDK's
`sensor_msgs` types with `ros2_names(voxel_ros2_headers PACKAGES sensor_msgs std_msgs)`
(`ports/ros2_names`: the SDK has no ROS 2 names since 0.4.0). The generated `sensor_msgs::msg::PointCloud2` is a namespace alias of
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
