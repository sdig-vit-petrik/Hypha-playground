// Copyright 2020 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef AUTOWARE__IMAGE_PROJECTION_BASED_FUSION__ROI_CLUSTER_FUSION_HPP_
#define AUTOWARE__IMAGE_PROJECTION_BASED_FUSION__ROI_CLUSTER_FUSION_HPP_

// hypha port: the logic of upstream's RoiClusterFusionNode (roi_cluster_fusion/node.hpp, node.cpp) without the fusion node it derives
// from (its subscriptions, its collectors, its tf buffer, its debugger): the three virtual functions of FusionNode as a class of
// their own, and the node of the port (inc/autoware_image_projection_based_fusion/roi_cluster_fusion_node.h) as the cycle that calls them
// (UPSTREAM.md, edit 2).

#include "autoware/image_projection_based_fusion/camera_projection.hpp"
#include "autoware/image_projection_based_fusion/utils/size_validation.hpp"
#include "autoware/image_projection_based_fusion/utils/utils.hpp"

#include <Eigen/Geometry>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/region_of_interest.hpp>
#include <tier4_perception_msgs/msg/detected_object_with_feature.hpp>
#include <tier4_perception_msgs/msg/detected_objects_with_feature.hpp>

#include <map>
#include <string>

namespace autoware::image_projection_based_fusion
{
using ClusterMsgType = tier4_perception_msgs::msg::DetectedObjectsWithFeature;
using RoiMsgType = tier4_perception_msgs::msg::DetectedObjectsWithFeature;
using DetectedObjectWithFeature = tier4_perception_msgs::msg::DetectedObjectWithFeature;
using RegionOfInterest = sensor_msgs::msg::RegionOfInterest;

const std::map<std::string, uint8_t> IOU_MODE_MAP{{"iou", 0}, {"iou_x", 1}, {"iou_y", 2}};

/// The parameters of RoiClusterFusionNode, with their upstream names.
struct RoiClusterFusionParameters
{
  std::string strict_iou_match_mode{"iou"};
  std::string rough_iou_match_mode{"iou_x"};
  bool use_cluster_semantic_type{false};
  bool only_allow_inside_cluster{false};
  double roi_scale_factor{1.1};
  ObjClassIoUThresh iou_threshold{};
  bool remove_unknown{true};
  double fusion_distance{100.0};
  double strict_iou_fusion_distance{100.0};
  PedestrianSizeValidationParams pedestrian_size_params;
};

class RoiClusterFusion
{
public:
  explicit RoiClusterFusion(const RoiClusterFusionParameters & parameters) : p_(parameters) {}

  /// upstream's preprocess: the output starts as the input clusters, all UNKNOWN unless `use_cluster_semantic_type`.
  void preprocess(ClusterMsgType & output_cluster_msg);

  /// upstream's fuse_on_single_image: the clusters of the input projected into the image of one camera (@p camera_projector, from
  /// the camera info, and @p cluster_to_camera the transform from the frame of the clusters to the camera's), matched with the ROIs
  /// of that image; the label of a matched ROI goes to the output's object.
  void fuse_on_single_image(
    const ClusterMsgType & input_cluster_msg, CameraProjection & camera_projector,
    const Eigen::Affine3d & cluster_to_camera, const RoiMsgType & input_rois_msg,
    ClusterMsgType & output_cluster_msg);

  /// upstream's postprocess: with `remove_unknown`, the objects that no ROI labelled are dropped.
  void postprocess(const ClusterMsgType & processing_msg, ClusterMsgType & output_msg);

private:
  bool is_far_enough(const DetectedObjectWithFeature & obj, const double distance_threshold);
  double cal_iou_by_mode(
    const sensor_msgs::msg::RegionOfInterest & roi_1,
    const sensor_msgs::msg::RegionOfInterest & roi_2, const std::string iou_mode);
  bool validateSizeForClass(const sensor_msgs::msg::PointCloud2 & cluster, const uint8_t label);

  RoiClusterFusionParameters p_;
  const float min_roi_existence_prob_ =
    0.1;  // keep small value to lessen affect on merger object stage
};

}  // namespace autoware::image_projection_based_fusion

#endif  // AUTOWARE__IMAGE_PROJECTION_BASED_FUSION__ROI_CLUSTER_FUSION_HPP_
