# Upstream: autoware_ekf_localizer

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_core |
| Tag | `1.10.0` |
| Commit | `384bcd47e6d2fd21e5954a915153aa5303b34a53` (384bcd4) |
| Packages | `localization/autoware_ekf_localizer` (the localizer), `common/autoware_kalman_filter` (the filter), `localization/autoware_localization_util` (`covariance_ellipse`) |
| Source | `.upstream/autoware_core`, cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package. Other upstream trees give headers: `autoware_utils` (`stop_watch`, the
covariance indices) and `autoware_internal_msgs` (a message), each cloned by `scripts/fetch-vendor.sh`; and the `LinearMath` of
tf2, which is the copy that `imu_filter_madgwick` carries (its `UPSTREAM.md` has where it is from).

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_core`: Apache License, Version 2.0. `NOTICE` is not copied.
- `third_party/autoware_utils_system/LICENSE` is that of `autoware_utils` (Apache 2.0).
- `third_party/tf2/LinearMath/`: each header carries its own licence text (zlib-style, "Copyright (c) 2003-2006 Gino van den
  Bergen / Erwin Coumans"), as in `imu_filter_madgwick`.
- `msg/autoware_internal_debug_msgs/`: `autoware_internal_msgs` (Apache 2.0, the licence above).

## Files taken from upstream, as they are

Byte for byte. The core is the filter, `ekf_localizer.{hpp,cpp}` with the utilities of `src/utils/`; the tests are its tests.

| Directory | Files (SHA-256, first 8) |
|---|---|
| `src/` (`localization/autoware_ekf_localizer/src/`) | `ekf_localizer.hpp` `af62c35d` |
| `src/utils/` | `aged_object_queue.hpp` `7352fc46`, `covariance.cpp` `033e29b8`, `covariance.hpp` `9adc1579`, `diagnostics.cpp` `46779569`, `diagnostics.hpp` `e4fa1c78`, `mahalanobis.cpp` `4c9405d6`, `mahalanobis.hpp` `a442ccca`, `matrix_types.hpp` `8a6833ed`, `measurement.cpp` `048ff121`, `measurement.hpp` `64274279`, `numeric.hpp` `5dfe5796`, `state_index.hpp` `c88a43c3`, `state_transition.cpp` `6ade2913`, `state_transition.hpp` `7e747a91`, `string.hpp` `06aa240f`, `warning_message.cpp` `ea877473`, `warning_message.hpp` `67ffab0b` |
| `test/`, `test/utils/` | `test_ekf_localizer.cpp` `69e91467`, `test_aged_object_queue.cpp` `d27ba469`, `test_covariance.cpp` `469d593c`, `test_mahalanobis.cpp` `a87c6ca4`, `test_measurement.cpp` `33cd72b4`, `test_numeric.cpp` `672fc192`, `test_state_transition.cpp` `59ca37f5`, `test_string.cpp` `45c2ec4d`, `test_warning_message.cpp` `20f1ee56` |
| `third_party/autoware_kalman_filter/` (`common/autoware_kalman_filter/`: `include/`, `src/`, `test/`) | `src/kalman_filter.cpp` `a51cfb04`, `src/time_delay_kalman_filter.cpp` `69a5e085`, `include/.../kalman_filter.hpp` `f60078c0`, `include/.../time_delay_kalman_filter.hpp` `c9f8c4a7`, `test/test_kalman_filter.cpp` `1c04998a`, `test/test_time_delay_kalman_filter.cpp` `55310c9e` |
| `third_party/autoware_utils_system/` (`autoware_utils` 1.11.0) | `autoware_utils_system/stop_watch.hpp` `8b0cb21e` |
| `third_party/autoware_utils_geometry/` (`autoware_utils` 1.11.0) | `autoware_utils_geometry/msg/covariance.hpp` `0d40ef2f` |

## Files with an edit

Every edited line is preceded by a `// hypha port:` comment (or, in a message, a `#` one).

| File | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `src/ekf_localizer.cpp` | 13 | `e5b2be78` | 1 |
| `src/utils/hyper_parameters.hpp` | 7 | `8bb79499` | 2 |
| `../autoware_internal_debug_msgs/msg/Float64Stamped.msg` (shared, see its README) | 2 | `b35138c0` | 3 |
| `third_party/autoware_localization_util/include/autoware/localization_util/covariance_ellipse.hpp` | 6 | `25634c31` | 4 |
| `third_party/autoware_localization_util/src/covariance_ellipse.cpp` | 28 | `64c3cb14` | 4 |
| `third_party/tf2/LinearMath/Matrix3x3.h`, `Quaternion.h` | 3, 2 | `d840b4bc`, `53fb3c06` | 5 |

`third_party/tf2/LinearMath/` are the six headers of `geometry2` (`8fef92a6b56a26e2b5be58d4d5c84dc4de5ee696`, ROS 1, in
`.upstream/geometry2`) that `imu_filter_madgwick` carries, the same files; `MinMax.h` `13a812d5`, `QuadWord.h` `b0a409f5`, `Scalar.h` `e18f485f` and `Vector3.h` `72680397`
are unchanged.

## Edits

1. **The time of a message**: a stamp of the SDK is `secs`, `nsecs` (`uint32_t`), upstream's is `sec`, `nanosec`: the lines of
   `measurement_update_pose`, `measurement_update_twist` and `compensate_rph_with_delay` that read or build one.
2. **`load_hyper_parameters(Node *)`** declares the parameters of an `rclcpp` node; the header declares it and includes the
   node. The declaration and the include are not here: the node reads the same parameters, by the same names, from the parameter
   file (`EkfLocalizerNode::readParameters`). `HyperParameters` is upstream's plain struct, as it is.
3. **The time of a message** (`Float64Stamped.msg`): as in `autoware_gnss_poser`, `builtin_interfaces/Time` is the SDK's `time`.
4. **`create_ellipse_marker`** is a `visualization_msgs` marker of the NDT scan matcher, which this package does not use: not
   declared, not defined. `calculate_xy_ellipse` is as it is; `tf2_geometry_msgs` (included, not used) is not included.
5. **`ROS_DEPRECATED`** of `<ros/macros.h>` is `[[deprecated]]`, as in `imu_filter_madgwick`.

## Files of upstream that are not taken

- `src/ekf_localizer_node.{hpp,cpp}`, the `rclcpp` node: the node of this port is native (below).
- `src/utils/hyper_parameters.cpp` (declares the parameters of an `rclcpp` node) and `src/utils/warning.hpp` (the logging of a
  node, `RCLCPP_WARN`): the node reads its parameters from the file and logs through `HYPHA_LOG`.
- `test/test_ekf_localizer_node_integration.cpp` and `test/utils/test_ekf_localizer_launch.py`: they run the `rclcpp` node.
- `config/`, `schema/`, `design/`, `launch/`, the README: the parameters are `config/autoware_ekf_localizer.toml`.

## Stand-ins

What upstream takes from `rclcpp`, `tf2`, `fmt` and `autoware_utils_geometry`, for the core and its tests to compile as they
are (`inc/`, on the include path before the system's):

| Header | What it gives |
|---|---|
| `rclcpp/time.hpp`, `rclcpp/rclcpp.hpp` (of `ports/rclcpp_stand_in/`, shared by the ports) | `rclcpp::Time` (seconds, nanoseconds, from a message stamp, `+ Duration`, `-`, comparison) and `rclcpp::Duration` (`from_seconds`): what the core and its tests use of them. `rclcpp.hpp` is the include of the tests. |
| `tf2/utils.hpp` | `tf2::getYaw` of a quaternion message, with the body of `tf2::impl::getYaw` (`tf2/impl/utils.h`) as it is, and the `LinearMath` types (`tf2::Vector3`, `tf2::Quaternion`) |
| `tf2/LinearMath/Quaternion.hpp` | the ROS 2 name of `tf2/LinearMath/Quaternion.h` of `third_party/tf2/LinearMath` |
| `fmt/core.h`, `fmt/format.h` | `fmt::format(format_string, args...)` as `std::vformat`: the replacement fields of the core (`{:.3f}`, `{:.4f}`, `{:f}`, `{}`) mean the same |
| `autoware_utils_geometry/geometry.hpp` | `create_point`, `get_rpy` and `create_quaternion_from_rpy` of `autoware_utils_geometry/geometry.hpp` with the bodies of `src/geometry/geometry.cpp`; the header itself pulls tf2, boost geometry and the planning messages |

## The node

`inc/autoware_ekf_localizer/ekf_localizer_node.h`, `src/ekf_localizer_node.cpp`: one cycle at `predict_frequency` (upstream's
`timer_control_`). A step does, in this order: the service `trigger_node_srv` (activate, deactivate); the initial pose, brought into
`pose_frame_id` with the latest transform (as `callback_initial_pose`: none found is the identity, and an error in the log); the
poses and the twists into the queues of the core (`callback_pose_with_covariance`, `callback_twist_with_covariance`); then
upstream's `timer_callback`: `update_step` at the time of the step, its warnings into the log (throttled by their own
`throttle_ms`), the diagnostics of an update, the estimate on eight outputs, the transform of the pose frame to `base_link`
(`pose2transform`), the merged diagnostics and the processing time. Upstream's second timer, `diagnostics_publish_timer_`,
is the rule in `updateDiagnostics`: the diagnostics leave every `diagnostics_publish_period`, and at once when the severity
increases.

Differences, all of the bus:

- Upstream's callbacks ran on two callback groups and the timer in parallel, under mutexes in the core. A cycle runs them in one
  step in the order above: a measurement is queued for the next update, as upstream's staging queues do.
- The inputs `in_pose_with_covariance` and `in_twist_with_covariance` are stale after `silence_ms = 5000`; the initial pose has no
  limit. The upstream node had none.
- `perStep(16)` measurements are kept in a step (the core's own queues hold 5 and 2).
- `estimated_yaw_bias`, `debug/processing_time_ms`, the odometry and the poses go out on every update that has an initial pose, as upstream's.

## Tests

| File | Source |
|---|---|
| `third_party/autoware_kalman_filter/test/*.cpp`, `test/test_ekf_localizer.cpp`, `test/utils/*.cpp` | upstream's, as they are |
| `test/test_ekf_localizer_step.cpp` | the node through `StepHarness`: nothing before the service and the initial pose, the diagnostics that say why; the initial pose, in another frame too; a drive that is followed; a prediction from the twist alone; a pose that is gated out; the diagnostics at the thresholds of the update count; their frequency; the service; the refusal of a value out of range |
| `test/startup_exit_code.cmake` | the node refuses a missing, ill-typed, out-of-range, unread or malformed parameter file with exit 78 and a second argument with exit 2 |

## The topic of the dynamic transforms (added)

`tf_topic` (default `/tf`) is the topic the node's transform input reads; `/tf_static` stays. `systems/autoware` has only static lookups here and sets `tf_topic = ""`: the node reads `/tf_static` only and so does not take part in the
`/tf` it sends (Hypha #404; see `autoware_crop_box_filter`).
