# Upstream: autoware_detected_object_feature_remover

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `perception/autoware_detected_object_feature_remover` |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package.

## Licence (as fact)

`LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0 (the package's `package.xml` says the same).

## Files taken from upstream, as they are

**3 files, byte for byte, no edit**: `include/autoware/detected_object_feature_remover/convert.hpp` (`947b03d3`), `lib/convert.cpp` (`6a74ccad`: the
conversion of the objects with features into objects, and of a cluster into a convex hull) and `test/test_convert.cpp`
(upstream's `test/test_detected_object_feature_remover_node.cpp`, `26c9e2e9`: it tests the conversion, not the node). The test passes as it is.

What upstream takes from ROS packages is not edited out: the ROS 2 names of the messages (`autoware_perception_msgs::msg::DetectedObjects`,
`tier4_perception_msgs::msg::DetectedObjectsWithFeature`, `geometry_msgs::msg::Point32`, ...) come from `ports/ros2_names`, and
`pcl_conversions/pcl_conversions.h` (`pcl::fromROSMsg`) is `inc/pcl_conversions/pcl_conversions.h`, which includes
`ports/autoware_pcl_conversions` (the subset for the SDK's PointCloud2, as `autoware_euclidean_cluster`). PCL and OpenCV (core, imgproc: the
convex hull) are the system's.

## Not taken

`src/detected_object_feature_remover_node.{hpp,cpp}` (the `rclcpp` node, with the published-time publisher and the agnocast wrapper), `launch/`,
`CMakeLists.txt`, `package.xml`, the docs and design files.

## The node (written for the port)

`inc/autoware_detected_object_feature_remover/feature_remover_node.h`, `src/feature_remover_node.cpp`, `src/autoware_detected_object_feature_remover.cpp`: a
triggered cycle that does what upstream's `objectCallback` does: each message of `input` is converted by `convertToDetectedObjects` and sent on `output`.
Upstream's queue of 1 on both ends is `max_queue_size` here (1 to 3, the depth of the policy of the objects with features), and the
parameter `run_convex_hull_conversion` (default false in upstream, set by no config file) is required in `config/autoware_detected_object_feature_remover.toml`.
`output_max_bytes` bounds the output's shared memory. The input is on the policy `cluster_objects` of the clustering's and the shape
estimation's output (the same type). The messages: `DetectedObjects.msg` is added to `ports/autoware_perception_msgs`.

## Tests

| File | Source |
|---|---|
| `test/test_convert.cpp` | upstream's, as it is |
| `test/test_feature_remover_step.cpp` | the node through `StepHarness`: the objects are sent as they are, without their clusters; a message without objects is sent empty; the messages of a step come out in order; with `run_convex_hull_conversion` an object's shape is the polygon of its cluster (four corners, the height of the cluster) at its centroid |
| `test/startup_exit_code.cmake` | the node refuses a missing, ill-typed, out-of-range, unread or malformed parameter file with exit 78 and a second argument with exit 2, and starts on the shipped one |
