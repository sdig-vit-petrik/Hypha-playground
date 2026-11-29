// Copyright 2024 Tier IV, Inc.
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

#include "autoware/probabilistic_occupancy_grid_map/utils/utils.hpp"

#include <Eigen/Geometry>

namespace autoware::occupancy_grid_map
{
namespace utils
{

// hypha port: the rigid transform of a pose, as tf2::transformToEigen(autoware_utils::pose2transform(pose)) makes it, in Eigen
// (UPSTREAM.md, edit 2).
Eigen::Matrix4f getTransformMatrix(const geometry_msgs::msg::Pose & pose)
{
  const Eigen::Quaterniond rotation(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  const Eigen::Isometry3d transform =
    Eigen::Translation3d(pose.position.x, pose.position.y, pose.position.z) * rotation;
  Eigen::Matrix4f tf_matrix = transform.matrix().cast<float>();
  return tf_matrix;
}

/**
 * @brief Get the Inverse Pose object
 *
 * @param input
 * @return geometry_msgs::msg::Pose inverted pose
 */
geometry_msgs::msg::Pose getInversePose(const geometry_msgs::msg::Pose & pose)
{
  // hypha port: tf2::Transform::inverse() in Eigen (UPSTREAM.md, edit 2): the conjugate of the rotation, and the position turned back.
  const Eigen::Quaterniond orientation(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  const Eigen::Quaterniond inverse_orientation = orientation.inverse();
  const Eigen::Vector3d inverse_position =
    -(inverse_orientation * Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z));
  geometry_msgs::msg::Pose inv_pose;
  inv_pose.position.x = inverse_position.x();
  inv_pose.position.y = inverse_position.y();
  inv_pose.position.z = inverse_position.z();
  inv_pose.orientation.x = inverse_orientation.x();
  inv_pose.orientation.y = inverse_orientation.y();
  inv_pose.orientation.z = inverse_orientation.z();
  inv_pose.orientation.w = inverse_orientation.w();
  return inv_pose;
}

}  // namespace utils
}  // namespace autoware::occupancy_grid_map
