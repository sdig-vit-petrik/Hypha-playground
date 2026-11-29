// Copyright 2024 TIER IV, Inc.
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

#ifndef AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_KERNEL_HPP_
#define AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_KERNEL_HPP_

// hypha port: the functions that upstream runs on the GPU (the `__device__` functions of utils_kernel.cu and the launch of its kernels)
// are functions of the host here, with the same bodies (UPSTREAM.md, edit 1).

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>

namespace autoware::occupancy_grid_map
{
namespace utils
{

void setCellValue(
  float wx, float wy, float origin_x, float origin_y, float resolution_inv, int size_x, int size_y,
  std::uint8_t value, std::uint8_t * costmap_tensor);

void raytrace(
  const float source_x, const float source_y, const float target_x, const float target_y,
  const float origin_x, float origin_y, const float resolution_inv, const int size_x,
  const int size_y, const std::uint8_t cost, std::uint8_t * costmap_tensor);

// hypha port: the points of a cloud, each of `points_step` bytes with x, y, z as floats at its start, turned by the transform.
void transformPointCloud(
  std::uint8_t * points, std::size_t num_points, std::size_t points_step,
  const Eigen::Matrix3f & rotation, const Eigen::Vector3f & translation);

}  // namespace utils
}  // namespace autoware::occupancy_grid_map

#endif  // AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_KERNEL_HPP_
