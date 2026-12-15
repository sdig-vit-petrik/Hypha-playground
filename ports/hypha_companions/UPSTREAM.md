# Upstream: hypha_companions

Not a port: the header-only library the ports share. `hypha_companions.cmake` says how a port links it.

## From Hypha

Hypha shipped these headers as opt-in companions of its C++ SDK until Hypha #550 moved them here. They use only the
SDK's installed headers. Licence: Apache-2.0, Hypha's.

| | |
|---|---|
| URL | https://github.com/sdig-vit-petrik/Hypha |
| Commit | `1e8e0fde` (the last with them: `crates/hypha-cxx/companions/`) |

- `include/hypha/tf/`: `Transforms` (the TF input of a cycle), `TransformBuffer` and the two broadcasters (helpers of a `hypha::testing::Bus`, for tests: a node has no plain subscriber or publisher), `BufferCore`,
  `testing::deliver` and `deliverStatic` for a `StepHarness`, `testing::feed` for a `McapReplay` (`replay.h`, which
  needs `hypha::testing_mcap`). Written for Hypha after tf2's API, not copied from it.
- `include/hypha/diagnostic_updater.h`, `diagnostic_status.h`, `diagnostic_functions.h`: `DiagnosticUpdater` and its
  tasks, after ROS's `diagnostic_updater`, not copied from it. The updater reports its checks to `~/state` through the
  SDK's public `hypha::reportChecks`.
- `include/hypha/camera_info.h`: the camera calibration in TOML as `sensor_msgs::CameraInfo`.
- `include/hypha/worker.h`: `sleepFor` and `sleepUntil`, a worker's sleep that ends at `Node::stopToken()`.
- `include/hypha/handover.h`: `Handover<Kinds...>`, the bounded queue from foreign threads to the step of a node: `attach(bell)` makes each push ring the bell, and the step takes with `tryPop()`. (It was the queue to the publishing worker thread of an application node; `pop()` and `popFor()` remain for a thread that waits.)
- `include/hypha/unaligned.h`: `UnalignedRef<T>`, what a mutable `PointCloud2Iterator` returns.

- `include/hypha/companions/cycle_timer.h`: `hypha::companions::CycleTimer`, a second rate inside a step, polled with
  the step's time. From `crates/hypha-cxx/include/hypha/cycle_timer.h` and the definitions in `src/runtime.cpp` at
  Hypha commit `37ca8939`, moved by Hypha #555; header-only here, with Hypha's `detail::periodFromHz` and
  `detail::saturatingMul` written out in it. Its own directory and namespace: until Hypha #555, the SDK installs
  `hypha::CycleTimer` in `<hypha/cycle_timer.h>`, and `<hypha/hypha.h>` includes it. `test/test_cycle_timer.cpp` is
  Hypha's `test/test_cycle_timer.cpp`, with `hypha::advanceSimTime` for its `test_types.h` helper.

`handover.h` and `tf/transform_buffer.h` log through `hypha/detail/report.h` of the SDK, an installed header but no
public API: a change there breaks them.

The tests in `test/` came along from `crates/hypha-cxx/companions/test/` and
`crates/hypha-cxx/test/test_sensor_msgs_companions.cpp`. `test/test_support.h` holds the helpers they took from
Hypha's `test_types.h`; `test/test_tf_replay.cpp` is the TF test of Hypha's `test_mcap_replay.cpp`, and
`test/data/mcap_replay_fixture.mcap` is Hypha's fixture of it, unchanged.

## From ROS common_msgs

| | |
|---|---|
| URL | https://github.com/ros/common_msgs |
| Tag | `1.13.2` (the last ROS 1 Noetic release of `sensor_msgs`) |
| Commit | `1230f39a7068d1d73d1039eb0eb970c922b6bcf7` |
| Directory | `sensor_msgs/include/sensor_msgs` |

The header-only files ROS 1 installs beside the `sensor_msgs` messages, in `third_party/common_msgs/include/sensor_msgs/`:
`point_cloud2_iterator.h` and its `impl/point_cloud2_iterator.h` (`PointCloud2Modifier`, `PointCloud2Iterator`,
`PointCloud2ConstIterator`), `image_encodings.h` and `distortion_models.h`. Licence: BSD 3-Clause, in the header of each
file (Willow Garage, Inc.; Open Source Robotics Foundation, Inc.). Not taken: `fill_image.h`, `point_field_conversion.h`
and `point_cloud_conversion.h` (no port uses them; the last needs `sensor_msgs/PointCloud`, which the SDK does not ship).

The files are unchanged but for edits marked `hypha port:`, all in `point_cloud2_iterator.h` and its `impl/`:

- They take a `hypha::View<sensor_msgs::PointCloud2>` too, a received cloud read in place, in a constructor of
  `PointCloud2ConstIterator` and its base, and `set_field` reads the fields of either.
- `PointCloud2Iterator` and its base take a `hypha::Loan<sensor_msgs::PointCloud2>`: a cloud written in place. The
  fields and `point_step` are those of `loan.message()`; the data are the loan's `capacity()` bytes.
- A field is read and written with `std::memcpy`, not through a `T&` on a cast pointer. The array of a view starts at
  any byte (the ROS 1 encoding has no padding) and a field may sit at an odd offset of a point, where a cast pointer is
  undefined behaviour. The base keeps no `T*`, only the byte pointers; `operator*` and `operator[]` of a
  `PointCloud2ConstIterator` return the value `T`, of a `PointCloud2Iterator` a `hypha::UnalignedRef<T>` that
  converts to `T` and assigns from it. Not source compatible: `float& r = *it`, `&*it` (and `printf("%f", *it)` or
  `std::max(*it, 1.0F)` on a mutable iterator).

The ROS 2 names `<sensor_msgs/point_cloud2_iterator.hpp>`, `image_encodings.hpp` and `distortion_models.hpp` are
written by `ports/ros2_names/ros2_names.cmake` and include these.
