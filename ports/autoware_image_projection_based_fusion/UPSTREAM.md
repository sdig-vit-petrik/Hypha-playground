# Upstream: autoware_image_projection_based_fusion (roi_cluster_fusion)

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `perception/autoware_image_projection_based_fusion` (the `roi_cluster_fusion` of its fusion nodes) |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above; `getHighestProbLabel` from `autoware_core` 1.10.0 (`.upstream/autoware_core`) |

The other fusion nodes (`roi_detected_object_fusion`, `roi_pointcloud_fusion`, `segmentation_pointcloud_fusion`, `pointpainting_fusion`) are not taken.
The pinhole camera model is `image_geometry`'s, which `ports/image_proc` carries (the two build one `image_geometry` library in one tree).

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0 (the same as `autoware_core`'s).

## Files taken from upstream

Every edited line is preceded by a `// hypha port:` comment; the numbers are the changed lines of `diff` with the upstream file, comments included.

| File (upstream path in `perception/autoware_image_projection_based_fusion/`) | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `src/camera_projection.cpp` | 5 | `9de57028` | 1 |
| `include/autoware/image_projection_based_fusion/camera_projection.hpp` (`inc/`) | 0 | `52a0f41b` | |
| `src/utils/geometry.cpp`, `include/.../utils/geometry.hpp` | 0, 0 | `7f333982`, `7693c9c8` | |
| `include/.../utils/size_validation.hpp` | 0 | `902d6079` | |
| `test/test_geometry.cpp`, `test/test_calc_iou_functions.cpp` | 0, 0 | `ee523a6f`, `e8199d81` | |
| `src/utils/utils.cpp` (`ObjClassIoUThresh::get_class_iou_thresh`, `check_camera_info`), `include/.../utils/utils.hpp` (their declarations) | | `9493410a`, `ddb2801c` | 1, 3 |
| `autoware_core` `common/autoware_object_recognition_utils/.../object_classification.hpp` (`inc/autoware/object_recognition_utils/`) | 0 | `18908de6` | |

Ported (the logic, in the order of the upstream code):

| Upstream | Port |
|---|---|
| `src/roi_cluster_fusion/node.cpp` (`a2fbe52f`) and `.../node.hpp` (`e0fb4dbe`): `RoiClusterFusionNode::preprocess`, `fuse_on_single_image`, `is_far_enough`, `cal_iou_by_mode`, `postprocess`, `validateSizeForClass`, `IOU_MODE_MAP`, the parameters | `src/roi_cluster_fusion.cpp`, `inc/.../roi_cluster_fusion.hpp`: `RoiClusterFusion` (the bodies line for line); the parameters are the TOML of `config/` |
| `src/fusion_node.cpp` (`b6103911`): `FusionNode`, the subscriptions, the collectors and the matching strategy (`advanced`), the camera infos and the projectors | `src/roi_cluster_fusion_node.cpp`, `inc/.../roi_cluster_fusion_node.h`: `RoiClusterFusionNode`, one cycle (edit 2) |

## Edits

1. **The camera info has its ROS 1 field names** (`K`, `D`: the SDK's `sensor_msgs::CameraInfo`): `camera_projection.cpp` and `check_camera_info`.
2. **The fusion node is a cycle, not a `FusionNode`**: `RoiClusterFusion` has upstream's three virtual functions of `RoiClusterFusionNode` as methods, and the
   things the base class gave them are arguments: the `CameraProjection` of the camera (built from its camera info, as the base class does when the
   info arrives) and the transform from the frame of the clusters into the camera's (an `Eigen::Affine3d`, looked up by the node from `Transforms`, at the
   stamp of the ROIs, as `getTransformStamped` was). The points of a cluster are transformed one by one (upstream's `tf2::doTransform` made a
   transformed cloud). The node does the part of `FusionNode` that a cycle needs, with upstream's `advanced` matching strategy reduced:
   a group is the clusters of one message (upstream's collector), waiting for one ROI message from each camera, which joins when its stamp is
   within `rois_timestamp_noise_window` of the clusters' stamp plus the camera's `rois_timestamp_offsets` (the nearest one); the group is fused when every
   camera has joined or can not (its newest ROIs are past the window), or when it has waited `msg3d_timeout_sec` from its arrival, checked in the next step
   (upstream: a timer of the collector). Upstream keeps `msg3d_noise_window`, `rois_timeout_sec`, `image_buffer_size`, the other strategy
   (`naive`), `publish_previous_but_late_output_msg`, `rosbag_length` and a collector for each message: not here. The debugger (`debug_mode`, the
   images with the boxes), the time keeper and `out_of_scope` (the `filter_scope_*` parameters, which only the debugger used) are not here.
3. **The utils are the two functions the fusion uses**: `utils.hpp` of upstream includes the fusion node, PCL and tf2, for functions of the other fusion
   nodes (`closest_cluster`, `updateOutputFusedObjects`, `getTransformStamped`, ...); `ObjClassIoUThresh` and `check_camera_info` are in a header and a
   source of their own, and `object_recognition_utils.hpp` is its one header that is used (`getHighestProbLabel`).
4. **The messages and the ROS 2 names** are the ports' (`ports/ros2_names`, `ports/autoware_perception_msgs/`, `ports/tier4_perception_msgs/`); the logger and its
   stream macros are `ports/rclcpp_stand_in` (with `RCLCPP_ERROR_STREAM` added).

## Not taken

- the `unrectify` projection is kept (`point_project_to_unrectified_image`, `approximate_camera_projection`: the grid of its cache), but nothing of the system uses it: the
  images of the Isuzu cameras are rectified before the detector (`ports/image_proc`), and their ROIs are in the rectified pixels;
- `src/debugger.cpp`, `fusion_collector.cpp`, `fusion_matching_strategy.cpp`, `fusion_node.cpp` (edit 2), the other fusion nodes, `test_pointpainting_fusion.cpp`,
  `test_utils.cpp` (it tests `closest_cluster`, which `roi_cluster_fusion` does not use).

## New, with no upstream counterpart

`src/roi_cluster_fusion_node.cpp`, `inc/autoware_image_projection_based_fusion/roi_cluster_fusion_node.h`, `src/autoware_roi_cluster_fusion.cpp`, `config/`,
`CMakeLists.txt`, and `test/` but the two upstream tests: `test_roi_cluster_fusion.cpp` (the fusion on a camera made by hand: a label from a matching ROI, an unmatched
cluster dropped, the IoU threshold of a class, the higher existence probability, a cloud behind the camera, the fusion distance, the pedestrian size) and
`test_roi_cluster_node.cpp` (the node on the harness with two cameras, their optical frames and camera infos: both cameras at once, a ROI that completes the group later, the
timeout, a ROI outside the window, a missing transform or camera info).
