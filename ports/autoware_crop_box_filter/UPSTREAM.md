# Upstream: autoware_crop_box_filter

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_core |
| Tag | `1.10.0` |
| Commit | `384bcd47e6d2fd21e5954a915153aa5303b34a53` (384bcd4) |
| Package | `sensing/autoware_crop_box_filter` |
| Source | `.upstream/autoware_core`, cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package: the files below are the ones of that clone.

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_core`: Apache License, Version 2.0. `NOTICE` is not copied.
- File headers of the taken files: "Licensed under the Apache License, Version 2.0", "Copyright 2026 TIER IV, Inc.".

## Files taken from upstream

The core and its unit test. The edits listed below are the only changes; each edited line is preceded by a
`// hypha port:` comment.

| Upstream file (under `sensing/autoware_crop_box_filter/`) | Port file | Edits |
|---|---|---|
| `src/crop_box_filter.hpp` | same path | 1, 4 |
| `src/crop_box_filter.cpp` | same path | 1, 2, 3, 4 |
| `test/test_crop_box_filter.cpp` | same path | 3 |

SHA-256 of the upstream files: `crop_box_filter.hpp` `1a8defa7...`, `crop_box_filter.cpp` `150645e5...`,
`test_crop_box_filter.cpp` `4b350e04...`.

## Edits

1. The core is a template over the type that holds a cloud, so that a cloud is read in place, as a view
   (`hypha::View<PointCloud2>`, Hypha #255), without a copy into a message: `validate_pointcloud2` and
   `CropBoxFilter::filter` are templates, instantiated at the end of `crop_box_filter.cpp` for `PointCloud2` and for
   `hypha::View<PointCloud2>`. The upstream test calls them with a message, as before.
2. `<tf2_eigen/tf2_eigen.hpp>` is not in the SDK: `tf2::transformToEigen` is a static `transform_to_eigen` in the same
   file (translation and the normalised quaternion as a rotation matrix; the two calls in the constructor use it).
3. The time stamp of the SDK is the ROS 1 one: `secs` and `nsecs` for `sec` and `nanosec` (one use in the core's
   message, three in the test).
4. The kept points are written where they are sent, into a loan of the node's output (Hypha #339), not into a message
   that the send copies again: `CropBoxFilter::filter` has an overload that takes the output's fields (`output`) and its
   bytes (`data`, at least the input's) and returns the count of the points with a NaN. Its body is upstream's
   `filter`: the point and its transformed `x`, `y` and `z` go into `data` with `memcpy`, at the offsets that the
   output iterators wrote at, and `width` and `row_step` are those of the points written. Upstream's `filter(cloud)`
   calls it with a message's bytes, so the upstream test runs the same code. `output_frame_id()` gives the node the
   frame of the output, which the loan is made with (a loan fixes the length of `frame_id`).

## Not taken

The node (`crop_box_filter_node.{hpp,cpp}`) and the integration test (`test_crop_box_filter_integration.cpp`, which
runs the node under rclcpp with a TF broadcaster): they are the ROS node. `launch/` and `package.xml` neither.
`config/crop_box_filter_node.param.yaml` is `config/autoware_crop_box_filter.toml`, with its names and values.

## Files the port writes (not upstream)

- The clouds are on `hypha::cloudQos`, the SDK's policy of a point cloud (publishers 1, subscribers 2, maxDepth 3), at both ports: a
  topic refuses a port that names another policy, so the nodes of a chain agree on it.
- `inc/autoware_crop_box_filter/crop_box_filter_node.h`, `src/crop_box_filter_node.cpp`: the triggered cycle node.
- `src/autoware_crop_box_filter.cpp`: `main`, one call of `hypha::runNode`.
- `config/autoware_crop_box_filter.toml`: the upstream parameters, and `max_queue_size`, `cloud_max_bytes`.
- `test/`: the step test, the start-up refusal script and the test TOMLs.

## What still differs from upstream: only what Hypha forces

- The two transforms (`input_pointcloud_frame` to `input_frame`, `input_frame` to `output_frame`) are looked up from the
  cycle's `Transforms` port when a cloud arrives, until found; upstream waited one second for them in its constructor and
  then ran without. A cloud that arrives while a needed transform is missing is logged as an error and not cropped (it
  would be in the wrong frame); upstream cropped it as if the frames were equal.
- No dynamic parameters: the box and `negative` are read when the node starts (no `on_set_parameters_callback`).
- The crop box polygon is sent on every cloud when its topic is configured, as the bus has no subscriber count here
  (upstream sent it when there were subscribers).
- Not taken: the processing-time and pipeline-latency debug topics and the published-time topic of `autoware_utils_debug`.
- The output is written into a loan of the output (edit 4), with one path (`Output::sendInPlace`): when the output has no
  slot free, the same bytes are written into memory of their own and sent as a message. The polygon is sent after the cloud.

## The topic of the dynamic transforms (added)

`tf_topic` (default `/tf`) is the topic the node's transform input reads, `/tf_static` stays. A node that steps on a cloud has to take in everything that
was sent on `/tf` since its last step, and a lockstep run stops it (`replay not faithful`, exit 70) when more than 32 samples are pending: with clouds
10 times a second and the EKF and the GNSS poser sending 150 transforms a second there are fifteen, and with a pause of the clouds there are hundreds.
`systems/autoware` has every frame the same and sets `tf_topic = ""`: the node reads `/tf_static` only.
