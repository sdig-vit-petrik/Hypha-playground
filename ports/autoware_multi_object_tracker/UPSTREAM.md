# Upstream: autoware_multi_object_tracker

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `perception/autoware_multi_object_tracker` |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package.

## Licence (as fact)

`LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0 (the package's `package.xml` says the same).
`third_party/mussp/LICENSE` and the headers of `third_party/tf2/LinearMath/` carry their own (Apache 2.0 and the zlib-style licence of
Bullet).

## Files taken from upstream, as they are

**92 files, byte for byte, no edit**: `include/` (the types, the object model, the trackers and their motion and shape models, the
association and its solver, the merger, the odometry, the uncertainty), `lib/` (their implementations, the wrapper of the muSSP solver
`lib/association/mu_successive_shortest_path/mu_ssp.cpp` among them), `src/processor/{input_manager,processor}.{hpp,cpp}`, and the tests
`test/test_{bench.cpp,uuid_generator.cpp,tracker_overlap_manager.cpp}`. What upstream takes from ROS packages is not edited out: it is `inc/` (below).

## Edited files (`// hypha port:` marks each edit)

| File | upstream sha256 | What differs |
|---|---|---|
| `src/multi_object_tracker_core.hpp`, `.cpp` | `657dc4d4`, `4dc8f981` | `MultiObjectTrackerInternalState::init` takes the clock and the transform buffer instead of an agnocast node; the call of the debug markers (`collectObjectInfo`) is gone from `process_measurement` |
| `src/debugger/debugger.hpp`, `.cpp` | `d719d0be`, `a9df1747` | the debugger keeps the timestamps and the judgement of the timing (the three `check*` functions as they are); its publishers (processing times, tentative objects, markers) and the diagnostic updater are the node's: `diagnosticStatus()` is `checkAllTiming` returning the status. `debug_object.{hpp,cpp}` (the markers, `visualization_msgs`) are not taken |
| `test/test_bench.hpp` | `1a6805bc` | no `rosbag2_cpp`, no `../src/multi_object_tracker_node.hpp` (the configurations are included from `autoware/multi_object_tracker/configurations.hpp`, where the node header had them from) |
| `test/test_utils.hpp`, `.cpp` | `1190ef2f`, `954bd0ac` | no `RosbagWriterHelper` and `RosbagReaderHelper` |
| `test/test_vehicle_tracker.cpp` | `dbda8e9c` | `ExportedPoseCovariance.PositionYawCorrelated` compares the two halves of `G * P * G^T` to `1e-12`, not with `EXPECT_DOUBLE_EQ` (4 ULP): Eigen sums the product in the order of the instruction set, and the two halves are 7 ULP apart on aarch64 (NEON), where upstream builds with AVX2 |
| `third_party/autoware_utils_geometry/` | `cc1441f3`, `26c62967` | `boost_polygon_utils.{hpp,cpp}` of `autoware_utils` 1.11.0 (9cb6f10) without the four overloads of `PredictedObject`, a message that the tracker has no use for; `boost_geometry.hpp` and `msg/covariance.hpp` as they are |

## Taken from other packages, as they are

- `third_party/mussp/`: muSSP, the solver of the assignment (`solve_muSSP`), `tier4/muSSP` `c79e98fd5e658f4f90c06d93472faa977bc873b9`, the
  version `autoware_core` pins in its `packages_above.repos`; `.upstream/muSSP`. The 8 sources of `muSSP/`.
- `third_party/autoware_utils_math/`: `normalization.hpp`, `unit_conversion.hpp`, `constants.hpp` of `autoware_utils` 1.11.0, as the ground filter carries them.
- `third_party/tf2/LinearMath/`: the headers of `geometry2` (`8fef92a6b56a26e2b5be58d4d5c84dc4de5ee696`, ROS 1) that `tf2::Transform` is
  made of, as they are; `ROS_DEPRECATED` and `<ros/macros.h>` they take from `inc/ros/macros.h`.
- `ports/unique_identifier_msgs/` (`UUID`, ROS jazzy `901599ee`) and the `Tracked*` messages in `ports/autoware_perception_msgs/`
  (`autoware_msgs` 1.13.0, `TrackedObject`, `TrackedObjects`, `TrackedObjectKinematics`), as they are. `autoware_perception_msgs` now depends
  on `unique_identifier_msgs`: the ports that declare it declare that first.

## Not taken

`src/multi_object_tracker_node.{hpp,cpp}` (the `rclcpp` node, with the agnocast wrapper and the published-time publisher),
`src/debugger/debug_object.{hpp,cpp}` (the markers), `test/test_multi_object_tracker.cpp` (the tests of the node: `rclcpp`, `rosbag2`,
the bag `test/data`), `test/test_bench_association.*` (a scenario of that test), `launch/`, `config/*.yaml` (converted: below),
`schema/`, `design/`, `image/`, `CMakeLists.txt`, `package.xml`, the README and the changelog.

## Stand-ins (`inc/`)

What upstream takes from `rclcpp`, `tf2`, `tf2_ros`, the agnocast wrapper and `autoware_utils`, for the files above to compile as they are:

| File | What it is |
|---|---|
| `ports/rclcpp_stand_in/inc/rclcpp/rclcpp.hpp` (and `time.hpp`, `clock.hpp`, `logging.hpp`, `node.hpp`, which include it; shared by the ports that take a stamp from rclcpp: one program may hold several of them) | `rclcpp::Time` and `Duration` on the SDK's time stamp (`secs`, `nsecs`), `rclcpp::Clock` as a holder that the node sets to the time of the step, an empty `Logger`, and the `RCLCPP_*` macros on the SDK's log (the printf formats of upstream are formatted before; the throttled forms take the period in ms) |
| `autoware/agnocast_wrapper/node.hpp` | `AUTOWARE_MESSAGE_CONST_SHARED_PTR(T)` is `const T *`: the message of the step |
| `autoware/agnocast_wrapper/tf2.hpp`, `tf2_ros/*.h`, `tf2/transform_datatypes.hpp` | the buffer of the odometry's lookups (`canTransform`, `lookupTransform`, `tf2::TransformException`, `tf2::TimePointZero`): a function that the node sets to the lookups of its `transforms` port, which never waits (upstream's lookup at a time waits up to 0.5 s for the transform) |
| `tf2/utils.hpp`, `.h`, `tf2/LinearMath/Quaternion.hpp` | `tf2::getYaw` with the body of `tf2::impl::getYaw` of `geometry2`, and the ROS 2 name of `Quaternion.h` |
| `tf2_geometry_msgs/tf2_geometry_msgs.hpp` | `toMsg` and `fromMsg` of the quaternion, vector, pose and transform, `doTransform` of a pose, and `transformCovariance`, with the bodies of `tf2_geometry_msgs.h` of `geometry2`, on the SDK's messages |
| `autoware_utils_geometry/geometry.hpp` | `calc_offset_pose`, `create_quaternion_from_yaw` and `create_translation`, with the bodies of `src/geometry/geometry.cpp` (the header pulls the planning messages) |
| `autoware_utils_debug/time_keeper.hpp` | the `TimeKeeper` and `ScopedTimeTrack` that measure nothing, of `ports/autoware_ground_filter/inc/` (`publish_processing_time_detail` is not taken) |
| `ros/macros.h` | `ROS_DEPRECATED` |

The ROS 2 names of the messages (`autoware_perception_msgs::msg::DetectedObjects`, `nav_msgs::msg::Odometry`, `unique_identifier_msgs::msg::UUID`, ...)
come from `ports/ros2_names`. Boost (geometry, uuid) and Eigen are the system's.

## The node (written for the port)

`inc/autoware_multi_object_tracker/multi_object_tracker_node.h`, `src/multi_object_tracker_node.cpp`, `src/autoware_multi_object_tracker.cpp`: a
cycle that does what upstream's node does around the core (`core::process_measurement`, `process_objects_batch`, `prepare_publishing_data`).
- The parameters are read as upstream's constructor reads them, by their names, from `config/autoware_multi_object_tracker.toml`, which is the
  three yaml files of upstream in one: `tracker_assignment`, `tracker_profiles` and `tracker_configs` are tables; `[[input_channels]]` is the
  list of the channels in the order of the ports (`detection01`, ...: `input/detectionNN/channel` of the launch file names the channel, here the entry
  is the channel, and the presets of `input_channels.param.yaml` are the values to copy); `match` is an array. A parameter that nothing reads is
  refused by Hypha, so one entry of upstream's matrix, `tracker_profiles.polygon_tracker.polygon.hazard` (no match list holds it), is not in the file.
- `ego_source = "odometry"` needs the topic of `[ports.inputs.odometry]`, `publish_merged_objects` and `publish_tentative_objects` need that of
  `[ports.outputs.merged_objects]` and `[ports.outputs.tentative_objects]`: the node refuses the start (exit 78) otherwise.
- The detections of a step are taken in the order of their stamps across the channels, and the odometry that arrived is buffered first
  (upstream ran the callbacks in the order of arrival). With `publish_on_timer = false` a step is made by each detection (the default of
  upstream); with it the cycle runs at 10 times `publish_rate` (upstream's publish timer) and the channel optimizer's timer is a `CycleTimer`.
- A transform that the lookup does not have at the stamp of a detection (newer than the newest `/tf`) is not waited for: the detection is not
  used (a throttled warning), where upstream waits up to 0.5 s.
- `output_max_bytes` bounds the output's shared memory (added), and the outputs have the policy `tracks`: one publisher, four readers, a depth
  of 8 (`PUBLICATIONS_PER_STEP` is the most a step sends).
- Not taken: `publish_processing_time`, `publish_processing_time_detail`, `publish_debug_markers` and the published-time publisher.

## Tests

| File | Source |
|---|---|
| `test/test_vehicle_tracker.cpp`, `test_tracker_overlap_manager.cpp`, `test_uuid_generator.cpp` | upstream's (49 tests), with `test_bench.*` and `test_utils.*` that they use: see the edits |
| `test/test_multi_object_tracker_step.cpp` | the node through `StepHarness`: a car at 10 m/s is one track with its velocity, the id stays and two objects have two, a track that is no more detected is dropped, a detection of another frame is brought into the world, the odometry as the ego source, and the publication by the timer |
| `test/startup_exit_code.cmake` | the node refuses a missing, ill-typed, out-of-range, unread or malformed parameter, an unknown tracker, a missing profile, no channel, an odometry or a merged output without its topic, with exit 78, and a second argument with exit 2, and starts on the shipped file |
