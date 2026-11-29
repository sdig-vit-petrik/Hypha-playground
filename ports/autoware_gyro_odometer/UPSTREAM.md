# Upstream: autoware_gyro_odometer

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_core |
| Tag | `1.10.0` |
| Commit | `384bcd47e6d2fd21e5954a915153aa5303b34a53` (384bcd4) |
| Package | `localization/autoware_gyro_odometer` |
| Source | `.upstream/autoware_core`, cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package.

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_core`: Apache License, Version 2.0. `NOTICE` is not copied.
- `third_party/autoware_utils_geometry/LICENSE` is that of `autoware_utils` (Apache 2.0).

## Files taken from upstream (`localization/autoware_gyro_odometer/`)

The core: the queues and the fusion (`gyro_odometer.{hpp,cpp}`), and the decision of the diagnostics
(`gyro_odometer_diagnostics.{hpp,cpp}`), which upstream wrote as pure functions with no node, clock or TF in them; and their two unit
tests. Edited lines carry a `// hypha port:` comment.

| File | Changed lines | SHA-256 of the upstream file | Edit |
|---|---|---|---|
| `src/gyro_odometer.hpp`, `src/gyro_odometer.cpp` | 0, 0 | `ec02f644`, `755535cc` | |
| `src/gyro_odometer_diagnostics.hpp` | 0 | `4f2f1bd9` | |
| `src/gyro_odometer_diagnostics.cpp` | 8 | `9906ae77` | 1 |
| `test/test_gyro_odometer.cpp` | 21 | `e7b4ca19` | 2, 3 |
| `test/test_gyro_odometer_diagnostics.cpp` | 0 | `9cdc6277` | |
| `third_party/autoware_utils_geometry/.../msg/covariance.hpp` | 0 | from `autoware_utils` 1.11.0 (9cb6f10) | |

## Edits

1. `fmt` is not in the SDK: the two `fmt::format` of the diagnostics are `std::format` (C++20), with the same format strings and the
   same text for a double.
2. The test's `builtin_interfaces/msg/time.hpp` is `std_msgs/msg/header.hpp`: the SDK's generated header of a type with a time field
   names `builtin_interfaces::msg::Time` (it is the SDK's `RosTime`).
3. The time stamp of the SDK has `secs` and `nsecs` (ROS 1), not `sec` and `nanosec`.

## `rclcpp/time.hpp` (a stand-in, in `ports/rclcpp_stand_in/inc/`)

The core's only use of rclcpp is `rclcpp::Time`: to hold a stamp, compare two and take the difference in seconds
(and `RCL_ROS_TIME`). `rclcpp/time.hpp` of `ports/rclcpp_stand_in/inc/` (shared by the ports: one program may hold several) is those operations on the SDK's stamp, and nothing of rclcpp. The core and the
test include `<rclcpp/time.hpp>` as upstream wrote it.

## Not taken

The node (`gyro_odometer_node.{hpp,cpp}`) and its test: they are the ROS node (agnocast wrapper, `autoware_utils_tf`, the
diagnostics interface, a timer). `config/gyro_odometer.param.yaml` is `config/autoware_gyro_odometer.toml`.

## Files the port writes (not upstream)

- `inc/autoware_gyro_odometer/gyro_odometer_node.h`, `src/gyro_odometer_node.cpp`, `src/autoware_gyro_odometer.cpp`: the cycle and `main`.
  The IMU is brought into `output_frame` as upstream's `transform_imu` does it: the latest transform (imu frame, output frame)
  rotates the angular velocity (tf2's `doTransform` of a vector), and the covariance is the largest variance on the diagonal.
  The node reads the twists and the IMU samples of a step in the order of their stamps (`visitArrivalsInOrder`); upstream read
  them in the order its callbacks ran.
  The cycle has one trigger, the IMU: the twists of the vehicle that arrived are read in the step it starts, so a twist waits for the next IMU
  sample (10 ms at 100 Hz). Two triggers of different publishers are two steps' worth of stamps that must ascend across the ports under simulated
  time without the lockstep, and the node stops when they do not (found on the Isuzu bag in `systems/autoware`).
- `rclcpp/time.hpp`: above (`ports/rclcpp_stand_in/`).
- `config/autoware_gyro_odometer.toml`, `test/test_gyro_odometer_step.cpp` (the node through StepHarness), the start-up refusal script.

## What still differs from upstream: only what Hypha forces

- The diagnostics are one `DiagnosticUpdater` task `status` of the node (`gyro_odometer: status`, every 100 ms), with the same keys, level
  and message; upstream's status was named `gyro_odometer_status`.
- No `logger_level_configure`.
- The inputs have a silence limit of 1 s (the node steps without a stale input and the diagnostics say which is missing); upstream had none.
- The first twist before any IMU sample is dropped, and a fusion needs a twist and an IMU sample after that: this is upstream's
  `concat_gyro_and_odometer`, which the core keeps.

## The topic of the dynamic transforms (added)

`tf_topic` (default `/tf`) is the topic the node's transform input reads; `/tf_static` stays. `systems/autoware` has only static lookups here and sets `tf_topic = ""`: the node reads `/tf_static` only and so does not take part in the
`/tf` it sends (Hypha #404; see `autoware_crop_box_filter`).
