# Upstream: autoware_shape_estimation

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `perception/autoware_shape_estimation` (the rule-based estimation; the TensorRT model is not taken) |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package.

## Licence (as fact)

`LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0. `third_party/autoware_utils_system/LICENSE` is
that of `autoware_utils` (Apache 2.0). `third_party/tf2/LinearMath/`: each header carries its own licence text, as in `imu_filter_madgwick`.

## Files taken from upstream, as they are

**42 files, byte for byte, no edit**: `include/autoware/shape_estimation/` (the interfaces, the models `bounding_box`, `convex_hull`, `cylinder`,
the correctors, the filters, `shape_estimator.hpp`), `lib/` (their sources: `model/`, `corrector/`, `filter/`, `shape_estimator.cpp`) and
two tests: `test/test_corrector_utils.cpp` (`11ff58da`) and `test/shape_estimation/test_shape_estimator.cpp` (`5fb7bb16`). Both pass as they are.

What upstream takes from ROS packages is in `inc/` and `third_party/` (below); the core needed no edit.

## Not taken

- `lib/tensorrt_shape_estimator.cpp` and its header (the model of TensorRT; CUDA): `use_ml_shape_estimator` is not a parameter here. Upstream
  builds it only `#ifdef USE_CUDA` too.
- `src/shape_estimation_node.{hpp,cpp}` (the `rclcpp` node), `test/test_shape_estimation_node.cpp` (it runs that node), launch, schema, config.

## Stand-ins (`inc/`, `third_party/`)

| Header | What it gives |
|---|---|
| `third_party/tf2/LinearMath/` | the `LinearMath` of tf2, the six headers of `imu_filter_madgwick` (`ROS_DEPRECATED` as `[[deprecated]]` there) |
| `tf2/utils.hpp`, `tf2/utils.h` | `tf2::getYaw` (the body of `tf2::impl::getYaw`) and the `LinearMath` types; `.h` is the ROS 1 name the upstream test includes |
| `tf2/LinearMath/{Quaternion,Matrix3x3}.hpp` | the ROS 2 names of the headers of `third_party/tf2/LinearMath` |
| `tf2_geometry_msgs/tf2_geometry_msgs.hpp` | `tf2::toMsg` of a quaternion (its four components) |
| `tf2_eigen/tf2_eigen.hpp` | `tf2::fromMsg` of a pose into an `Eigen::Affine3d`, as the package writes it (the quaternion as it is) |
| `autoware_utils/geometry/geometry.hpp` | `get_rpy` and `create_quaternion_from_rpy`, with the bodies of `autoware_utils_geometry` |
| `pcl_conversions/pcl_conversions.h`, `sensor_msgs/point_cloud2_iterator.hpp` | `pcl::fromROSMsg` and `toROSMsg`, and the iterators, for the SDK's PointCloud2 (`ports/autoware_pcl_conversions/`, as `autoware_euclidean_cluster`) |

PCL, OpenCV (core, imgproc: the minimum area rectangle of the bounding box) and Boost (`optional`, `math::tools::minima` of the optional
`use_boost_bbox_optimizer`) are the system's.

## The node (written for the port)

`inc/autoware_shape_estimation/shape_estimation_node.h`, `src/shape_estimation_node.cpp`, `src/autoware_shape_estimation.cpp`: a triggered cycle that
does what upstream's callback does, in the same order: nothing while nobody reads `objects` (`Output::hasSubscribers`); each cluster that has points
is converted to PCL, its shape and pose estimated by `ShapeEstimator::estimateShapeAndPose` by its label (with the reference yaw and shape size for a
vehicle if the parameters ask), one that fails is sent as UNKNOWN, or dropped (`fix_filtered_objects_label_to_unknown`); the shape and the pose are
written into the object, which keeps its cluster. `autoware_utils::deg2rad(10)` is `10 * pi / 180`. The parameters have the upstream names in
`config/autoware_shape_estimation.toml`, with `max_queue_size` and `output_max_bytes` added (as in `autoware_euclidean_cluster`); the output is on
the policy of the clustering's output (the same type). Added by the issue family (#12, #14), not upstream: a `DiagnosticUpdater` task `status`
(objects estimated, not estimated), always OK.

## Tests

| File | Source |
|---|---|
| `test/test_corrector_utils.cpp`, `test/shape_estimation/test_shape_estimator.cpp` | upstream's, as they are |
| `test/test_shape_estimation_step.cpp` | the node through `StepHarness`: a car cluster is a bounding box of a car's size at its pose, the label and the cluster kept; a pedestrian is a cylinder, an unknown a polygon; an empty cluster is skipped and the diagnostics count; 20 objects keep their order |
| `test/startup_exit_code.cmake` | the node refuses a missing, ill-typed, out-of-range, unread or malformed parameter file with exit 78 and a second argument with exit 2, and starts on the shipped one |
