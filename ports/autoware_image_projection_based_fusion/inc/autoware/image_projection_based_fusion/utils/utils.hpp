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

#ifndef AUTOWARE__IMAGE_PROJECTION_BASED_FUSION__UTILS__UTILS_HPP_
#define AUTOWARE__IMAGE_PROJECTION_BASED_FUSION__UTILS__UTILS_HPP_

// hypha port: the part of upstream's utils.hpp that roi_cluster_fusion uses (ObjClassIoUThresh, check_camera_info): the rest
// needs the fusion node of upstream, PCL and tf2 (edit 3 of UPSTREAM.md).

#include <sensor_msgs/msg/camera_info.hpp>

#include <cstdint>

namespace autoware::image_projection_based_fusion
{

struct ObjClassIoUThresh
{
  float UNKNOWN;
  float CAR;
  float TRUCK;
  float BUS;
  float TRAILER;
  float MOTORCYCLE;
  float BICYCLE;
  float PEDESTRIAN;
  float ANIMAL;
  float HAZARD;
  float get_class_iou_thresh(const uint8_t label);
};

bool check_camera_info(const sensor_msgs::msg::CameraInfo & camera_info);

}  // namespace autoware::image_projection_based_fusion

#endif  // AUTOWARE__IMAGE_PROJECTION_BASED_FUSION__UTILS__UTILS_HPP_
