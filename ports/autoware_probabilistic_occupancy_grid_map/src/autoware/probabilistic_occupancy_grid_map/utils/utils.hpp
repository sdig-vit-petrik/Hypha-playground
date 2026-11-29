// Copyright 2023 TIER IV, Inc.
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

#ifndef AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_HPP_
#define AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_HPP_

#include "autoware/probabilistic_occupancy_grid_map/cost_value/cost_value.hpp"

// hypha port: the functions that need ROS (the transform of a cloud and the lookups of a pose through tf2, the cloud on the device)
// are not here; the node transforms with the Transforms port of the cycle (UPSTREAM.md, edit 2).
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>

#include <Eigen/Core>
#include <geometry_msgs/msg/pose.hpp>

#include <string>

namespace autoware::occupancy_grid_map
{
namespace utils
{

Eigen::Matrix4f getTransformMatrix(const geometry_msgs::msg::Pose & pose);

// get inverted pose
geometry_msgs::msg::Pose getInversePose(const geometry_msgs::msg::Pose & pose);

// Declare a parameter that has no default, through the node parameters interface rather than the
// node itself, so that initRosParam() works with any node type that exposes the interface.
template <typename T>
T declareParameter(
  rclcpp::node_interfaces::NodeParametersInterface & parameters, const std::string & name)
{
  const rclcpp::ParameterValue value{T{}};
  return parameters
    .declare_parameter(name, value.get_type(), rcl_interfaces::msg::ParameterDescriptor{}, false)
    .get<T>();
}

}  // namespace utils
}  // namespace autoware::occupancy_grid_map

#endif  // AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_HPP_
