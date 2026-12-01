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

#include "autoware/image_projection_based_fusion/roi_cluster_fusion.hpp"

#include <autoware/image_projection_based_fusion/utils/geometry.hpp>
#include <autoware/object_recognition_utils/object_classification.hpp>  // hypha port: the one header of the package that is used (edit 3)

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::image_projection_based_fusion
{
using autoware::object_recognition_utils::getHighestProbLabel;
using autoware_perception_msgs::msg::ObjectClassification;

void RoiClusterFusion::preprocess(ClusterMsgType & output_cluster_msg)
{
  // reset cluster semantic type
  if (!p_.use_cluster_semantic_type) {
    for (auto & feature_object : output_cluster_msg.feature_objects) {
      feature_object.object.classification.front().label =
        autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
      feature_object.object.existence_probability = 0.0;
    }
  }
}


// hypha port: the camera projector and the transform of the frame of the clusters into the camera's are the caller's (the node
// reads them from its inputs); upstream's debugger and time keeper are not here (edit 2 of UPSTREAM.md)
void RoiClusterFusion::fuse_on_single_image(
  const ClusterMsgType & input_cluster_msg, CameraProjection & camera_projector,
  const Eigen::Affine3d & cluster_to_camera, const RoiMsgType & input_rois_msg,
  ClusterMsgType & output_cluster_msg)
{
  const sensor_msgs::msg::CameraInfo & camera_info = camera_projector.getCameraInfo();

  std::map<std::size_t, RegionOfInterest> m_cluster_roi;

  for (std::size_t i = 0; i < input_cluster_msg.feature_objects.size(); ++i) {
    if (input_cluster_msg.feature_objects.at(i).feature.cluster.data.empty()) {
      continue;
    }

    if (is_far_enough(input_cluster_msg.feature_objects.at(i), p_.fusion_distance)) {
      continue;
    }

    // hypha port: the points are transformed one by one where upstream's doTransform made a transformed cloud of them (the
    // `debugger_ && out_of_scope(...)` filter is not here: it belongs to the debugger)
    const sensor_msgs::msg::PointCloud2 & cluster = input_cluster_msg.feature_objects.at(i).feature.cluster;

    int min_x(camera_info.width), min_y(camera_info.height), max_x(0), max_y(0);
    std::vector<Eigen::Vector2d> projected_points;
    projected_points.reserve(cluster.data.size());
    for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(cluster, "x"), iter_y(cluster, "y"),
         iter_z(cluster, "z");
         iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const Eigen::Vector3d camera_point =
        cluster_to_camera * Eigen::Vector3d(*iter_x, *iter_y, *iter_z);
      const float x = static_cast<float>(camera_point.x());
      const float y = static_cast<float>(camera_point.y());
      const float z = static_cast<float>(camera_point.z());
      if (z <= 0.0) {
        continue;
      }

      Eigen::Vector2d projected_point;
      if (camera_projector.calcImageProjectedPoint(cv::Point3d(x, y, z), projected_point)) {
        const int px = static_cast<int>(projected_point.x());
        const int py = static_cast<int>(projected_point.y());

        min_x = std::min(px, min_x);
        min_y = std::min(py, min_y);
        max_x = std::max(px, max_x);
        max_y = std::max(py, max_y);

        projected_points.push_back(projected_point);
      }
    }
    if (projected_points.empty()) {
      continue;
    }

    sensor_msgs::msg::RegionOfInterest roi;
    roi.x_offset = min_x;
    roi.y_offset = min_y;
    roi.width = max_x - min_x;
    roi.height = max_y - min_y;
    m_cluster_roi.emplace(i, roi);
  }

  for (const auto & feature_obj : input_rois_msg.feature_objects) {
    int index = -1;
    bool associated = false;
    double max_iou = 0.0;
    const auto obj_label = getHighestProbLabel(feature_obj.object.classification);
    const float obj_class_iou_threshold = p_.iou_threshold.get_class_iou_thresh(obj_label);
    auto image_roi = feature_obj.feature.roi;
    sanitizeROI(image_roi, camera_info.width, camera_info.height);
    const bool is_roi_label_known = obj_label != ObjectClassification::UNKNOWN;
    for (const auto & cluster_map : m_cluster_roi) {
      double iou(0.0);
      bool use_rough_iou_match = is_far_enough(
        input_cluster_msg.feature_objects.at(cluster_map.first), p_.strict_iou_fusion_distance);
      auto cluster_roi = cluster_map.second;
      sanitizeROI(cluster_roi, camera_info.width, camera_info.height);
      if (use_rough_iou_match || (!is_roi_label_known)) {
        iou = cal_iou_by_mode(cluster_roi, image_roi, p_.rough_iou_match_mode);
      } else {
        iou = cal_iou_by_mode(cluster_roi, image_roi, p_.strict_iou_match_mode);
      }

      const bool passed_inside_cluster_gate =
        p_.only_allow_inside_cluster ? is_inside(image_roi, cluster_roi, p_.roi_scale_factor) : true;
      if (max_iou < iou && passed_inside_cluster_gate) {
        index = cluster_map.first;
        max_iou = iou;
        associated = true;
      }
    }

    if (!associated) {
      continue;
    }

    if (!output_cluster_msg.feature_objects.empty()) {
      auto & fused_object = output_cluster_msg.feature_objects.at(index).object;
      const bool is_roi_existence_prob_higher =
        fused_object.existence_probability <= feature_obj.object.existence_probability;
      const bool is_roi_iou_over_threshold = obj_class_iou_threshold < max_iou;

      if (is_roi_iou_over_threshold && is_roi_existence_prob_higher) {
        // Get the label from the image ROI
        const uint8_t roi_label = getHighestProbLabel(feature_obj.object.classification);

        // Get the cluster pointcloud for 3D size validation
        const auto & cluster_pointcloud =
          input_cluster_msg.feature_objects.at(index).feature.cluster;

        const bool passes_size_validation = validateSizeForClass(cluster_pointcloud, roi_label);

        if (passes_size_validation) {
          fused_object.classification = feature_obj.object.classification;
          // Update existence_probability for fused objects
          fused_object.existence_probability =
            std::clamp(feature_obj.object.existence_probability, min_roi_existence_prob_, 1.0f);
        }
      }
    }
  }
}

bool RoiClusterFusion::is_far_enough(
  const DetectedObjectWithFeature & obj, const double distance_threshold)
{
  const auto & position = obj.object.kinematics.pose_with_covariance.pose.position;
  return position.x * position.x + position.y * position.y >
         distance_threshold * distance_threshold;
}

double RoiClusterFusion::cal_iou_by_mode(
  const sensor_msgs::msg::RegionOfInterest & roi_1,
  const sensor_msgs::msg::RegionOfInterest & roi_2, const std::string iou_mode)
{
  switch (IOU_MODE_MAP.at(iou_mode)) {
    case 0 /* use iou mode */:
      return calcIoU(roi_1, roi_2);

    case 1 /* use iou_x mode */:
      return calcIoUX(roi_1, roi_2);

    case 2 /* use iou_y mode */:
      return calcIoUY(roi_1, roi_2);
    default:
      return 0.0;
  }
}


void RoiClusterFusion::postprocess(
  const ClusterMsgType & processing_msg, ClusterMsgType & output_msg)
{
  output_msg = processing_msg;

  if (p_.remove_unknown) {
    // filter by object classification and existence probability
    output_msg.feature_objects.clear();
    for (const auto & feature_object : processing_msg.feature_objects) {
      const auto obj_label = getHighestProbLabel(feature_object.object.classification);
      if (
        obj_label != ObjectClassification::UNKNOWN ||
        feature_object.object.existence_probability >= min_roi_existence_prob_) {
        output_msg.feature_objects.push_back(feature_object);
      }
    }
  }
}

bool RoiClusterFusion::validateSizeForClass(
  const sensor_msgs::msg::PointCloud2 & cluster, const uint8_t label)
{
  // NOTE: Currently only validate pedestrians, the other classes are passed through
  switch (label) {
    case ObjectClassification::PEDESTRIAN:
      return validatePedestrianSize(cluster, p_.pedestrian_size_params);
    default:
      return true;
  }
}


}  // namespace autoware::image_projection_based_fusion
