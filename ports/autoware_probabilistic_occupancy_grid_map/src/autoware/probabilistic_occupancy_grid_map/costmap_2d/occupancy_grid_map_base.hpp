// Copyright 2021 Tier IV, Inc.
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
/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Eitan Marder-Eppstein
 *         David V. Lu!!
 *********************************************************************/

#ifndef AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__COSTMAP_2D__OCCUPANCY_GRID_MAP_BASE_HPP_
#define AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__COSTMAP_2D__OCCUPANCY_GRID_MAP_BASE_HPP_

// hypha port: CUDA is not used (UPSTREAM.md, edit 1): the point clouds are read on the host (`HostPointCloud2`), and the unit
// conversion is the one of autoware_utils_math.
#include "autoware/probabilistic_occupancy_grid_map/utils/host_pointcloud.hpp"

#include <autoware_utils_math/unit_conversion.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>

#include <Eigen/Core>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace autoware::occupancy_grid_map
{
namespace costmap_2d
{
using geometry_msgs::msg::Pose;
using sensor_msgs::msg::PointCloud2;

class OccupancyGridMapInterface : public nav2_costmap_2d::Costmap2D
{
public:
  // hypha port: no `use_cuda` (UPSTREAM.md, edit 1)
  OccupancyGridMapInterface(
    const unsigned int cells_size_x, const unsigned int cells_size_y, const float resolution);

  // hypha port: the clouds are on the host (UPSTREAM.md, edit 1)
  virtual void updateWithPointCloud(
    [[maybe_unused]] const HostPointCloud2 & raw_pointcloud,
    [[maybe_unused]] const HostPointCloud2 & obstacle_pointcloud,
    [[maybe_unused]] const Pose & robot_pose, [[maybe_unused]] const Pose & scan_origin) {};

  void updateOrigin(double new_origin_x, double new_origin_y) override;

  void resetMaps() override;

  virtual void initRosParam(rclcpp::node_interfaces::NodeParametersInterface & parameters) = 0;

  void setHeightLimit(const double min_height, const double max_height);

  double min_height_;
  double max_height_;

  // hypha port: autoware_utils_math (UPSTREAM.md, edit 3)
  const double min_angle_ = autoware_utils_math::deg2rad(-180.0);
  const double max_angle_ = autoware_utils_math::deg2rad(180.0);
  const double angle_increment_inv_ = 1.0 / autoware_utils_math::deg2rad(0.1);

  Eigen::Matrix4f mat_map_, mat_scan_;

  // hypha port: `isCudaEnabled`, `setCudaStream`, `getDeviceCostmap` and `copyDeviceCostmapToHost` are not here (UPSTREAM.md, edit 1)
protected:
  rclcpp::Logger logger_{rclcpp::get_logger("pointcloud_based_occupancy_grid_map")};
  rclcpp::Clock clock_{RCL_ROS_TIME};

  double resolution_inv_;
  bool first_iteration_{true};
  // hypha port: the stream and the memory of the device are not here (UPSTREAM.md, edit 1)
};

}  // namespace costmap_2d
}  // namespace autoware::occupancy_grid_map

#endif  // AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__COSTMAP_2D__OCCUPANCY_GRID_MAP_BASE_HPP_
