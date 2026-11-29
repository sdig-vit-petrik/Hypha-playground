# Upstream: autoware_concatenate_and_time_sync

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `sensing/autoware_pointcloud_preprocessor` (the `concatenate_and_time_sync_node` of `concatenate_data/`) |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package. The message definitions come from `autoware_msgs` (1.13.0), cloned by
`scripts/fetch-vendor.sh`; `third_party/` has headers of `autoware_core` and point_cloud_msg_wrapper that the core needs.

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0. `NOTICE` is not copied.
- File headers of the taken files: "Licensed under the Apache License, Version 2.0", "Copyright 2025 TIER IV, Inc.".
- `third_party/point_cloud_msg_wrapper/LICENSE` is that of point_cloud_msg_wrapper (Apache 2.0, Apex.AI). The messages are Apache 2.0.

## Files taken from upstream

The ROS-free cores that upstream split out of the node (collector state machine, matching policies, concatenation of a group, info and
diagnostics), and four of its unit tests. Every edited line is preceded by a `// hypha port:` comment; the numbers are the changed
lines of `diff` with the upstream file, comments included.

| File (upstream path in `sensing/autoware_pointcloud_preprocessor/`; the port's `src/autoware/pointcloud_preprocessor/` is its `include/autoware/pointcloud_preprocessor/`) | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `concatenate_data/collector_info.hpp`, `cloud_collector_core.hpp`, `matching_policy.hpp`, `matching_strategy_type.hpp`, `concatenation_diagnostics.hpp` | 0 each | `37690b35`, `02e74e0b`, `884e2ad9`, `b1c07c3c`, `3417b9d7` | |
| `diagnostics/format_utils.hpp`, `utility/memory.hpp` | 0, 0 | `c37a0eb6`, `077086d9` | |
| `src/utility/memory.cpp` | 0 | `6fb6af26` | |
| `src/concatenate_data/matching_policy.cpp`, `concatenation_diagnostics.cpp`, `combine_cloud_handler_base.cpp`, `conversion.hpp` | 0 each | `8022b2df`, `8a02491f`, `349f4eb6`, `a3c2f2bc` | |
| `concatenate_data/concatenation_info_manager.hpp` | 3 | `b6779761` | 3 |
| `concatenate_data/combine_cloud_handler_base.hpp` | 3 | `d6a9f614` | 3 |
| `concatenate_data/combine_cloud_handler.hpp` | 22 | `64bd2e91` | 1, 3, 4 |
| `src/concatenate_data/combine_cloud_handler.cpp` | 32 | `9bf6c16a` | 1, 2, 4 |
| `src/concatenate_data/time_utils.hpp` | 27 | `911361a4` | 3, 4 |
| `test/test_matching_policy.cpp`, `test_concatenation_diagnostics.cpp` | 0, 0 | `c97d7a3b`, `9213ae4f` | |
| `test/test_concatenation_info.cpp` | 65 | `c7288552` | 3, 4 |
| `test/test_concatenate_node_unit.cpp` (the port's `test/test_combine_cloud_handler.cpp`) | 171 | `791a176d` | 1, 2, 5 |

`third_party/`, unchanged: `autoware_point_types/` (`autoware_core` 1.10.0, `common/autoware_point_types/include/`) and
`point_cloud_msg_wrapper/` (with the one edit of `autoware_ground_filter`: `<algorithm>`). They are the ones of
`autoware_euclidean_cluster`. `PointXYZIRC` needs PCL's point types, so PCL (the system's) is linked, as `autoware_ground_filter` does.

Messages, as they are (the SDK generates the types; the directory is shared, `ports/autoware_sensing_msgs/msg/`):
`ConcatenatedPointCloudInfo.msg` and `SourcePointCloudInfo.msg` of `autoware_sensing_msgs` (`autoware_msgs` 1.13.0).

## Edits

1. **A cloud is read in place, as a view** (`hypha::ViewPtr<PointCloud2>`, as in `autoware_ground_filter`): `PointCloud2ConstPtr` is declared in
   `combine_cloud_handler.hpp`, and the `sensor_msgs::msg::PointCloud2::ConstSharedPtr` parameters of the handler take it. The collector core is
   a template over the type that holds a cloud, and the node instantiates it with a view; nothing of it is edited.
2. **The SDK's `sensor_msgs/point_cloud2_iterator.h`** for ROS 2's `.hpp`: it has the constructor that reads a view.
3. **`builtin_interfaces/msg/time.hpp`** is not a header of the SDK: `builtin_interfaces::msg::Time` is named by the generated headers of the
   messages that have a time field (`ports/ros2_names`), and the include is replaced by the header of `std_msgs/Header`.
4. **The time stamp of the SDK is the ROS 1 one**: `secs` and `nsecs` for `sec` and `nanosec`.
5. **The unit test of the handler**: the test fixture built the upstream node and a `CloudCollector` (rclcpp), for the four collector
   tests (`TestSetAndGet*CollectorInfo`, `TestProcessSingleCloud`, `TestProcessMultipleCloud`) and to call the collector's `concatenate_pointclouds`.
   Those tests are not taken (the collector of the port is `CloudCollectorCore`, which `test/test_concatenate_step.cpp` drives through the
   node); the other five call the handler's `combine_pointclouds` directly, and `RCLCPP_INFO` of the node's logger is the standard error.

## Not taken

- `concatenate_and_time_sync_node.{hpp,ipp,cpp}`: the ROS node. `cloud_collector.{hpp,ipp,cpp}` (one rclcpp timer for each collector) and `collector_matcher.{hpp,ipp,cpp}`
  (the hand-off between the node, the collectors and the policies): the node of the port does it in one cycle (`selectCollector`
  is `CollectorMatcher::match_cloud_to_collector` and `set_collector_info`, and the free or oldest collector of `cloud_callback`).
  `traits.hpp` neither.
- `concatenate_pointclouds.{hpp,cpp}` (the earlier concatenation node of the package) and `time_synchronizer/` (a node of its own).
- `test_concatenate_node_characterization.cpp` (an rclcpp component test of 2100 lines) and `test_concatenate_node_component.py`: they run the
  ROS node. The behaviours they pin are the ones of `test/test_concatenate_step.cpp`: grouping by arrival and by stamp, the timeout, a missing
  transform, a late group and a looped bag, a layout that is not PointXYZIRC, the motion compensation with and without a twist.
- `launch/`, `package.xml`. `config/concatenate_and_time_sync_node.param.yaml` is `config/autoware_concatenate_and_time_sync.toml`, with its names and values
  (`input_topics`, `maximum_queue_size` and `synchronized_pointcloud_postfix` differ, see below).

## Files the port writes (not upstream)

- The clouds are on `hypha::cloudQos`, the SDK's policy of a point cloud (publishers 1, subscribers 2, maxDepth 3), at every cloud port:
  a topic refuses a port that names another policy, so the nodes of a chain agree on it.
- `inc/autoware_concatenate_and_time_sync/concatenate_and_time_sync_node.h`, `src/concatenate_and_time_sync_node.cpp`: the triggered cycle node.
- `src/autoware_concatenate_and_time_sync.cpp`: `main`, one call of `hypha::runNode`.
- `config/autoware_concatenate_and_time_sync.toml`: the upstream parameters, and `max_queue_size`, `cloud_max_bytes`, `tf_topic`.
- `test/`: the step test, the bus test, the start-up refusal script and the test TOMLs.

## What still differs from upstream: only what Hypha forces

- **The inputs are tables.** `input_topics` (a list of topics) is `input_names`, a list of names; each name is a cloud port, whose topic
  and `silence_ms` are in `[ports.inputs.<name>]`, as in `twist_mux`: a table cannot be enumerated, so the names are given. The name is what
  the topic is in upstream: the key of the collectors, of the info, of the diagnostics and the position in `lidar_timestamp_offsets` and
  `lidar_timestamp_noise_window`. The synchronized clouds are the outputs `<name>_synchronized` (upstream: the topic with its last element
  replaced by `synchronized_pointcloud_postfix`), when `publish_synchronized_pointcloud` is true.
- **The timeout is checked in each step**, not by a timer of each collector. Every cloud steps the node (all the clouds are triggers) and
  the first step at or after `timeout_sec` from the first cloud of a group sends it; with no cloud, the fallback step of the triggers runs
  after the shortest `silence_ms` of the inputs since the last step, which is when a group that is not complete is sent if no other cloud
  comes. `silence_ms` of the inputs is therefore a choice of the file that bounds the delay of a group (200 ms with `timeout_sec = 0.2`),
  and a cloud that arrives later than its `silence_ms` after it was sent is not delivered. The collector's arrival time is the step's time.
- **The twist (or odom) is read in the step before the clouds of it**; upstream's callbacks ran in the order they came.
- **The transform of a cloud's frame into `output_frame`** is looked up from the cycle's `Transforms` port when the cloud arrives, at its
  stamp, and cached by the core as upstream's (the latest per frame: the extrinsics are static); upstream waited one second for it. A frame
  with none is dropped from the group, said in the info (`STATUS_INVALID`) and in the diagnostics, as upstream does.
- **`maximum_queue_size` is `max_queue_size`**, 1 to 3, the depth of the service policy of the clouds: upstream's default is 5.
- **The diagnostics** are one `DiagnosticArray` of one status for each concatenation, from upstream's `build_diagnostic_status`
  (`autoware_utils::DiagnosticsInterface` is not carried); the processing time of the step is the wall time of it.
- Not taken: `debug_mode` (the log of each cloud and the collector), the processing-time, cyclic-time and pipeline-latency debug topics
  of `autoware_utils_debug`, and the published-time topic.
- **The output is the core's result, copied into the output**: the loan path of `autoware_voxel_downsample` is not used (the core builds the
  XYZIRC cloud, a transformed one and a compensated one before it appends to the concatenation). A cloud that waits in a collector for the
  others of its group outlives its step, so the node copies it (`hypha::toMessage`, as `hypha/view.h` asks for a view that is kept) when the collector
  keeps it; a cloud that completes its group in its own step is read in place and never copied.
- **A group is freed when it is sent**, not by the next cloud (`manage_collector_list`): its clouds are not held past the step. A cloud that is
  late for a group starts a group of its own either way (upstream does not join a finished collector); with three collectors the one that
  was second best for it could be chosen instead of the free one, which only differs when two groups overlap.
- The input clouds must be in the layout of `PointXYZIRC`, as upstream requires (a cloud that is not is logged as an error and left out).
- An unknown `matching_strategy.type` or `input_twist_topic_type` is a refused configuration (exit 78, never restarted), as the other values of
  the file; upstream's node threw from its constructor.

## The topic of the dynamic transforms (added)

`tf_topic` (default `/tf`) is the topic the node's transform input reads; `/tf_static` stays. A system whose clouds are all in one frame sets
`tf_topic = ""` (see the crop box's `UPSTREAM.md`).
