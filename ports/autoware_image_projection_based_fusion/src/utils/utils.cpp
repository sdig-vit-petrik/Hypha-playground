// Copyright 2022 TIER IV, Inc.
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

// hypha port: the two functions of upstream's utils.cpp that roi_cluster_fusion uses (edit 3 of UPSTREAM.md).
#include "autoware/image_projection_based_fusion/utils/utils.hpp"

// hypha port: the logger and its stream macros, which upstream's utils.hpp included (the stand-in of ports/rclcpp_stand_in)
#include <rclcpp/rclcpp.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <sensor_msgs/distortion_models.hpp>

#include <string>

namespace autoware::image_projection_based_fusion
{

using Label = autoware_perception_msgs::msg::ObjectClassification;

float ObjClassIoUThresh::get_class_iou_thresh(const uint8_t label)
{
  switch (label) {
    case Label::UNKNOWN:
      return UNKNOWN;
    case Label::CAR:
      return CAR;
    case Label::TRUCK:
      return TRUCK;
    case Label::BUS:
      return BUS;
    case Label::TRAILER:
      return TRAILER;
    case Label::MOTORCYCLE:
      return MOTORCYCLE;
    case Label::BICYCLE:
      return BICYCLE;
    case Label::PEDESTRIAN:
      return PEDESTRIAN;
    case Label::ANIMAL:
      return ANIMAL;
    case Label::HAZARD:
      return HAZARD;
    default:
      return UNKNOWN;
  }
}
bool check_camera_info(const sensor_msgs::msg::CameraInfo & camera_info)
{
  const bool is_supported_model =
    (camera_info.distortion_model == sensor_msgs::distortion_models::PLUMB_BOB ||
     camera_info.distortion_model == sensor_msgs::distortion_models::RATIONAL_POLYNOMIAL);
  if (!is_supported_model) {
    RCLCPP_ERROR_STREAM(
      rclcpp::get_logger("image_projection_based_fusion"),
      "check_camera_info: Unsupported distortion model: " << camera_info.distortion_model);
    return false;
  }
  // hypha port: the field D of the SDK's CameraInfo (edit 1 of UPSTREAM.md)
  const bool is_supported_distortion_param =
    (camera_info.D.size() == 5 || camera_info.D.size() == 8);
  if (!is_supported_distortion_param) {
    RCLCPP_ERROR_STREAM(
      rclcpp::get_logger("image_projection_based_fusion"),
      "check_camera_info: Unsupported distortion coefficients size: " << camera_info.D.size());
    return false;
  }
  return true;
}

}  // namespace autoware::image_projection_based_fusion
