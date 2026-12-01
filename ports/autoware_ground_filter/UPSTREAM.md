# Upstream: autoware_ground_filter

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_core |
| Tag | `1.10.0` |
| Commit | `384bcd47e6d2fd21e5954a915153aa5303b34a53` (384bcd4) |
| Package | `perception/autoware_ground_filter` |
| Source | `.upstream/autoware_core`, cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package. Three other upstream trees give headers, each cloned by
`scripts/fetch-vendor.sh` (`third_party/`, below).

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_core`: Apache License, Version 2.0. `NOTICE` is not copied.
- `third_party/autoware_utils_math/LICENSE` is that of `autoware_utils` (Apache 2.0);
  `third_party/point_cloud_msg_wrapper/LICENSE` is that of `point_cloud_msg_wrapper` (Apache 2.0, Apex.AI).

## Files taken from upstream (`perception/autoware_ground_filter/`)

The core and its unit tests. Every edited line is preceded by a `// hypha port:` comment (a `#define`, an include, a
type); the numbers are the changed lines of `diff` with the upstream file, comments included.

| File | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `src/data.hpp` | 8 | `9385389e` | 1, 2 |
| `src/grid.hpp` | 19 | `7d266380` | 3, 4, 5 |
| `src/ground_filter.hpp` | 25 | `fe62882b` | 1, 2, 3, 6, 11 |
| `src/ground_filter.cpp` | 71 | `cca8090d` | 1, 6, 7, 10, 11 |
| `src/sanity_check.hpp`, `src/sanity_check.cpp` | 16, 22 | `7cf140b0`, `0faa312f` | 1, 8 |
| `test/test_ground_filter.cpp` | 19 | `d8501e00` | 9 |
| `test/test_sanity_check.cpp` | 0 | `671abb5a` | |

## Edits

1. **A cloud is read in place, as a view** (`hypha::ViewPtr<PointCloud2>`, Hypha #255): `PointCloud2ConstPtr` in `data.hpp`
   and `ground_filter.hpp`; two `sensor_msgs::msg::PointCloud2::ConstSharedPtr` parameters of `ground_filter.cpp` become
   `PointCloud2ConstPtr`. The upstream test's `make_shared<PointCloud2>` converts to it. The layout checks of
   `sanity_check` are templates over the type that holds the cloud (a message or a view), instantiated in `sanity_check.cpp`.
2. **`pcl_conversions` is a ROS package**: `pcl::getFieldIndex` (data.hpp) and, for the test, `pcl::toROSMsg` and
   `pcl::fromROSMsg` are in `ports/autoware_pcl_conversions/inc/autoware_pcl_conversions/hypha_pcl_conversions.hpp` (shared with `autoware_euclidean_cluster`), for the SDK's `PointCloud2`. PCL itself
   (`PointIndices`, `PointXYZ`, the point traits) is the system's: `brew install pcl`, `libpcl-dev`.
3. **The time keeper**: `autoware_utils_debug/time_keeper.hpp` publishes over rclcpp. `inc/autoware_ground_filter/time_keeper.hpp`
   has the same names (`TimeKeeper`, `ScopedTimeTrack`) and keeps nothing; the core uses them only behind
   `if (time_keeper_)`, which the node never sets (see below).
4. **`autoware_utils_geometry/geometry.hpp`** pulls tf2, boost geometry and the planning messages:
   `inc/autoware_ground_filter/geometry.hpp` has the two functions the core calls, `get_point` and `calc_distance3d`, as
   upstream writes them (`geometry_msgs::build<Point>()` is an aggregate here).
5. **`M_PIf`, `M_PI_2f`, `M_PI_4f`** are glibc extensions; the libm of macOS has none. `grid.hpp` defines them, with glibc's values,
   when they are missing.
6. `tl::expected` is `std::expected` (C++23): the include, the return type of `filter()`, `tl::unexpected`.
7. **`abs()` of a float**: the 8 unqualified calls are `std::abs`. With glibc an unqualified `abs()` can be C's
   `int abs(int)`, which truncates the float; on macOS both are the same.
8. See 1.
9. The test: no rclcpp (`rclcpp::Clock().now()` is a fixed time stamp, `rclcpp::init` and `shutdown` are dropped), the
   `pcl_conversions` include (2), `cloud_` is a view (1). `TestTimeKeeper` runs against the stand-in of 3, so it checks only that
   a time keeper can be set.
10. **The view is not kept past the step**: `process()` sets the member `in_cloud_` to the cloud, and upstream's `shared_ptr` kept it until the
    next cloud. A view that outlives its step is copied by the SDK (and logged as an error); `filter()` resets the member before it returns.
11. **The output is written where it is sent**, into a loan of the node's output (Hypha #339), not into a message that the send
    copies again: `GroundFilter::filter` has an overload that takes the output's fields (`output`) and its bytes (`data`, at least
    the input's). Its body is upstream's `filter`, and `extractObjectPoints` copies the non-ground points into the bytes. Upstream's
    `filter(in_cloud)` calls it with a message's bytes, so the upstream tests run the same code.

## Headers of other upstream packages (`third_party/`)

Taken unchanged unless said, each file with its upstream path below the directory named:

| Directory | From | Files |
|---|---|---|
| `autoware_utils_math/` | `autoware_utils` 1.11.0 (9cb6f10), `autoware_utils_math/include/` | `constants.hpp`, `normalization.hpp`, `unit_conversion.hpp` |
| `autoware_point_types/` | `autoware_core` 1.10.0, `common/autoware_point_types/include/` | `autoware/point_types/types.hpp`, `memory.hpp` |
| `point_cloud_msg_wrapper/` | gitlab.com/ApexAI/point_cloud_msg_wrapper, 0a62aff, `point_cloud_msg_wrapper/include/` | `*.hpp`; **one edit**: `point_cloud_msg_wrapper.hpp` includes `<algorithm>` (an upstream omission: `std::find_if`, which ROS's headers bring in) |

## Not taken

The node (`ground_filter_node.{hpp,cpp}`) and the integration test (`test_ground_filter_integration.cpp`): they are the ROS node.
`config/ground_filter.param.yaml` is `config/autoware_ground_filter.toml` with its names and values.

## Files the port writes (not upstream)

- `inc/autoware_ground_filter/ground_filter_node.h` (its clouds are on `hypha::cloudQos`, the SDK's policy of a point cloud, as every cloud
  port of a chain has to be), `src/ground_filter_node.cpp`, `src/autoware_ground_filter.cpp`: the
  triggered cycle (the parameters of the upstream constructor, `input` and `output` ports) and `main`.
- `inc/autoware_ground_filter/{time_keeper,geometry}.hpp` and `ports/autoware_pcl_conversions/` (shared): edits 2 to 4.
- `config/autoware_ground_filter.toml`: the upstream parameters, `wheel_base_m` and `vehicle_height_m` (the vehicle of
  `autoware_vehicle_info_utils`' `vehicle_info.param.yaml`: 2.74 m and 2.5 m), `max_queue_size`, `cloud_max_bytes`.
- `test/`: `test_ground_filter_step.cpp` (the node through StepHarness), the start-up refusal script.

## What still differs from upstream: only what Hypha forces

- No dynamic parameters (`on_set_parameters_callback`): the parameters are read when the node starts.
- `use_indices`, `latched_indices`, `approximate_sync` are not offered: the core ignores the indices (`filter()` takes a cloud
  only), and `message_filters` is not in the SDK.
- `publish_processing_time_detail` is not offered (the time keeper of edit 3 keeps nothing), nor are the debug topics
  (cyclic and processing time) and the published-time topic.
- The vehicle is two parameters, not the vehicle description.
- The output is written into a loan of the output (edit 11), with one path (`Output::sendInPlace`): when the output has no
  slot free, the same bytes are written into memory of their own and sent as a message. A cloud the core refuses sends nothing.
