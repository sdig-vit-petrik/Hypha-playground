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

#include "autoware/probabilistic_occupancy_grid_map/costmap_2d/occupancy_grid_map_fixed_kernel.hpp"
#include "autoware/probabilistic_occupancy_grid_map/utils/utils_kernel.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>

namespace autoware::occupancy_grid_map
{
namespace costmap_2d::map_fixed
{

static constexpr float RANGE_DISCRETIZATION_RESOLUTION = 0.001f;

// hypha port: __float_as_uint and __uint_as_float of CUDA
static inline std::uint32_t floatAsUint(float value) { return std::bit_cast<std::uint32_t>(value); }
static inline float uintAsFloat(std::uint32_t value) { return std::bit_cast<float>(value); }

static void prepareTensorKernel(
  const std::size_t idx, const float * __restrict__ input_pointcloud, const std::size_t num_points,
  const std::size_t points_step, const std::size_t angle_bins, const std::size_t range_bins,
  const float min_height, const float max_height, const float min_angle,
  const float angle_increment_inv, const float range_resolution_inv,
  const Eigen::Matrix3f * __restrict__ rotation_map,
  const Eigen::Vector3f * __restrict__ translation_map,
  const Eigen::Matrix3f * __restrict__ rotation_scan,
  const Eigen::Vector3f * __restrict__ translation_scan, std::uint64_t * __restrict__ points_tensor)
{
  if (idx >= num_points) {
    return;
  }

  Eigen::Map<const Eigen::Vector3f> point(input_pointcloud + idx * points_step);

  if (
    point.z() > max_height || point.z() < min_height || !std::isfinite(point.x()) ||
    !std::isfinite(point.y()) || !std::isfinite(point.z())) {
    return;
  }

  Eigen::Vector3f map_point = (*rotation_map) * point + (*translation_map);
  Eigen::Vector3f scan_point = (*rotation_scan) * map_point + (*translation_scan);

  float angle = std::atan2(scan_point.y(), scan_point.x());
  int angle_bin_index = static_cast<int>((angle - min_angle) * angle_increment_inv);
  float range = std::sqrt(scan_point.y() * scan_point.y() + scan_point.x() * scan_point.x());
  // hypha port: the bin is checked as a float before it is converted: the conversion of a float that no int holds (a point very far
  // away) is undefined on the host, where it is the hardware's on the GPU (UPSTREAM.md, edit 1).
  const float range_bin = range * range_resolution_inv;
  if (!(range_bin < static_cast<float>(range_bins))) {
    return;
  }
  int range_bin_index = static_cast<int>(range_bin);

  if (
    angle_bin_index < 0 || angle_bin_index >= angle_bins || range_bin_index < 0 ||
    range_bin_index >= range_bins) {
    return;
  }

  std::uint64_t range_int = static_cast<std::int64_t>(range / RANGE_DISCRETIZATION_RESOLUTION);
  std::uint32_t world_x_int = floatAsUint(map_point.x());
  std::uint32_t world_y_int = floatAsUint(map_point.y());

  // Can not use std::uint64_t for cuda reasons...
  static_assert(
    sizeof(std::uint64_t) == sizeof(unsigned long long int),
    "unsigned long long int is not 8 bytes");
  unsigned long long int range_and_x_int = (range_int << 32) | world_x_int;
  unsigned long long int range_and_y_int = (range_int << 32) | world_y_int;

  std::uint64_t * element_address =
    points_tensor + 2 * (angle_bin_index * range_bins + range_bin_index);

  // hypha port: atomicMin, one point after the other; a minimum does not depend on the order
  element_address[0] = std::min<std::uint64_t>(element_address[0], range_and_x_int);
  element_address[1] = std::min<std::uint64_t>(element_address[1], range_and_y_int);
}

static void fillEmptySpaceKernel(
  const std::size_t idx, const std::uint64_t * __restrict__ points_tensor, const std::size_t angle_bins,
  const std::size_t range_bins, const float map_resolution_inv, const float scan_origin_x,
  const float scan_origin_y, const float map_origin_x, const float map_origin_y,
  const int num_cells_x, const int num_cells_y, std::uint8_t empty_value,
  std::uint8_t * __restrict__ costmap_tensor)
{
  

  int angle_bin_index = idx / range_bins;
  int range_bin_index = idx % range_bins;

  std::uint64_t range_and_x =
    points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 0];
  std::uint32_t range_int = range_and_x >> 32;

  if (range_int == 0xFFFFFFFF) {
    return;
  }

  std::uint64_t range_and_y =
    points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 1];
  float world_x = uintAsFloat(range_and_x & 0xFFFFFFFF);
  float world_y = uintAsFloat(range_and_y & 0xFFFFFFFF);

  if (world_x < map_origin_x || world_y < map_origin_y) {
    return;
  }

  autoware::occupancy_grid_map::utils::raytrace(
    scan_origin_x, scan_origin_y, world_x, world_y, map_origin_x, map_origin_y, map_resolution_inv,
    num_cells_x, num_cells_y, empty_value, costmap_tensor);
}

static void fillUnknownSpaceKernel(
  const std::size_t idx, const std::uint64_t * __restrict__ raw_points_tensor,
  const std::uint64_t * __restrict__ obstacle_points_tensor, const float distance_margin,
  const std::size_t angle_bins, const std::size_t range_bins, const float map_resolution_inv,
  const float scan_origin_x, const float scan_origin_y, const float map_origin_x,
  const float map_origin_y, const int num_cells_x, const int num_cells_y,
  std::uint8_t free_space_value, std::uint8_t no_information_value,
  std::uint8_t * __restrict__ costmap_tensor)
{
  

  int angle_bin_index = idx / range_bins;
  int range_bin_index = idx % range_bins;

  if (range_bin_index == range_bins - 1) {
    return;
  }

  std::uint64_t obs_range_and_x =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 0];
  std::uint64_t obs_range_and_y =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 1];
  std::uint32_t obs_range_int = obs_range_and_x >> 32;
  float obs_range = obs_range_int * RANGE_DISCRETIZATION_RESOLUTION;
  float obs_world_x = uintAsFloat(obs_range_and_x & 0xFFFFFFFF);
  float obs_world_y = uintAsFloat(obs_range_and_y & 0xFFFFFFFF);

  if (obs_range_int == 0xFFFFFFFF || obs_world_x < map_origin_x || obs_world_y < map_origin_y) {
    return;
  }

  int next_raw_range_bin_index = range_bin_index + 1;
  int next_obs_range_bin_index = range_bin_index + 1;

  for (; next_raw_range_bin_index < range_bins - 1; next_raw_range_bin_index++) {
    std::uint64_t next_raw_range_and_x =
      raw_points_tensor[2 * (angle_bin_index * range_bins + next_raw_range_bin_index) + 0];
    std::uint32_t next_raw_range_int = next_raw_range_and_x >> 32;
    float next_raw_range = next_raw_range_int * RANGE_DISCRETIZATION_RESOLUTION;

    if (next_raw_range_int != 0xFFFFFFFF && std::abs(next_raw_range - obs_range) > distance_margin) {
      break;
    }
  }

  for (; next_obs_range_bin_index < range_bins - 1; next_obs_range_bin_index++) {
    std::uint64_t next_obs_range_and_x =
      obstacle_points_tensor[2 * (angle_bin_index * range_bins + next_obs_range_bin_index) + 0];
    std::uint32_t next_obs_range_int = next_obs_range_and_x >> 32;

    if (next_obs_range_int != 0xFFFFFFFF) {
      break;
    }
  }

  const std::uint64_t next_obs_range_and_x =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + next_obs_range_bin_index) + 0];
  const std::uint64_t next_obs_range_and_y =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + next_obs_range_bin_index) + 1];
  const std::uint32_t next_obs_range_int = next_obs_range_and_x >> 32;
  const float next_obs_world_x = uintAsFloat(next_obs_range_and_x & 0xFFFFFFFF);
  const float next_obs_world_y = uintAsFloat(next_obs_range_and_y & 0xFFFFFFFF);

  const std::uint64_t next_raw_range_and_x =
    raw_points_tensor[2 * (angle_bin_index * range_bins + next_raw_range_bin_index) + 0];
  const std::uint64_t next_raw_range_and_y =
    raw_points_tensor[2 * (angle_bin_index * range_bins + next_raw_range_bin_index) + 1];
  const std::uint32_t next_raw_range_int = next_raw_range_and_x >> 32;
  const float next_raw_world_x = uintAsFloat(next_raw_range_and_x & 0xFFFFFFFF);
  const float next_raw_world_y = uintAsFloat(next_raw_range_and_y & 0xFFFFFFFF);

  if (next_obs_range_int == 0xFFFFFFFF) {
    if (
      next_raw_range_int == 0xFFFFFFFF || next_raw_world_x < map_origin_x ||
      next_raw_world_y < map_origin_y) {
      return;
    }

    // if there is no more obstacles after the current one but there are more raw points
    // the space between the current obstacle and the next raw point flagged as no_information_value
    autoware::occupancy_grid_map::utils::raytrace(
      obs_world_x, obs_world_y, next_raw_world_x, next_raw_world_y, map_origin_x, map_origin_y,
      map_resolution_inv, num_cells_x, num_cells_y, no_information_value, costmap_tensor);

    autoware::occupancy_grid_map::utils::setCellValue(
      next_raw_world_x, next_raw_world_y, map_origin_x, map_origin_y, map_resolution_inv,
      num_cells_x, num_cells_y, free_space_value, costmap_tensor);
    return;
  }

  float next_obs_range = next_obs_range_int * RANGE_DISCRETIZATION_RESOLUTION;
  float obs_to_obs_distance = next_obs_range - obs_range;

  if (obs_to_obs_distance <= distance_margin) {
    return;
  } else if (next_raw_range_int == 0xFFFFFFFF) {
    // fill with no information between obstacles

    if (next_obs_world_x < map_origin_x || next_obs_world_y < map_origin_y) {
      return;
    }

    autoware::occupancy_grid_map::utils::raytrace(
      obs_world_x, obs_world_y, next_obs_world_x, next_obs_world_y, map_origin_x, map_origin_y,
      map_resolution_inv, num_cells_x, num_cells_y, no_information_value, costmap_tensor);

    return;
  }

  float next_raw_range = next_raw_range_int * RANGE_DISCRETIZATION_RESOLUTION;
  float raw_to_obs_distance = std::abs(next_raw_range - obs_range);

  if (raw_to_obs_distance < obs_to_obs_distance) {
    // fill with free space between raw and obstacle

    if (next_raw_world_x < map_origin_x || next_raw_world_y < map_origin_y) {
      return;
    }

    autoware::occupancy_grid_map::utils::raytrace(
      obs_world_x, obs_world_y, next_raw_world_x, next_raw_world_y, map_origin_x, map_origin_y,
      map_resolution_inv, num_cells_x, num_cells_y, no_information_value, costmap_tensor);

    autoware::occupancy_grid_map::utils::setCellValue(
      next_raw_world_x, next_raw_world_y, map_origin_x, map_origin_y, map_resolution_inv,
      num_cells_x, num_cells_y, free_space_value, costmap_tensor);
    return;
  } else {
    // fill with no information between obstacles

    if (next_obs_world_x < map_origin_x || next_obs_world_y < map_origin_y) {
      return;
    }

    autoware::occupancy_grid_map::utils::raytrace(
      obs_world_x, obs_world_y, next_obs_world_x, next_obs_world_y, map_origin_x, map_origin_y,
      map_resolution_inv, num_cells_x, num_cells_y, no_information_value, costmap_tensor);

    return;
  }
}

static void fillObstaclesKernel(
  const std::size_t idx, const std::uint64_t * __restrict__ obstacle_points_tensor, const float distance_margin,
  const std::size_t angle_bins, const std::size_t range_bins, const float map_resolution_inv,
  const float map_origin_x, const float map_origin_y, const int num_cells_x, const int num_cells_y,
  std::uint8_t obstacle_value, std::uint8_t * __restrict__ costmap_tensor)
{
  

  int angle_bin_index = idx / range_bins;
  int range_bin_index = idx % range_bins;

  std::uint64_t range_and_x =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 0];
  std::uint64_t range_and_y =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 1];

  std::uint32_t range_int = range_and_x >> 32;
  float range = range_int * RANGE_DISCRETIZATION_RESOLUTION;
  float world_x = uintAsFloat(range_and_x & 0xFFFFFFFF);
  float world_y = uintAsFloat(range_and_y & 0xFFFFFFFF);

  if (range < 0.0 || range_int == 0xFFFFFFFF) {
    return;
  }

  autoware::occupancy_grid_map::utils::setCellValue(
    world_x, world_y, map_origin_x, map_origin_y, map_resolution_inv, num_cells_x, num_cells_y,
    obstacle_value, costmap_tensor);

  // Look for the next obstacle point
  int next_obs_range_bin_index = range_bin_index + 1;
  for (; next_obs_range_bin_index < range_bins - 1; next_obs_range_bin_index++) {
    std::uint64_t next_obs_range_and_x =
      obstacle_points_tensor[2 * (angle_bin_index * range_bins + next_obs_range_bin_index) + 0];
    std::uint32_t next_obs_range_int = next_obs_range_and_x >> 32;

    if (next_obs_range_int != 0xFFFFFFFF) {
      break;
    }
  }

  next_obs_range_bin_index = std::min<int>(next_obs_range_bin_index, range_bins - 1);

  std::uint64_t next_obs_range_and_x =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 0];
  std::uint64_t next_obs_range_and_y =
    obstacle_points_tensor[2 * (angle_bin_index * range_bins + range_bin_index) + 1];

  std::uint32_t next_obs_range_int = next_obs_range_and_x >> 32;
  float next_obs_range = next_obs_range_int * RANGE_DISCRETIZATION_RESOLUTION;
  float next_obs_world_x = uintAsFloat(next_obs_range_and_x & 0xFFFFFFFF);
  float next_obs_world_y = uintAsFloat(next_obs_range_and_y & 0xFFFFFFFF);

  if (next_obs_range_int == 0xFFFFFFFF || std::abs(next_obs_range - range) > distance_margin) {
    return;
  }

  if (next_obs_world_x < map_origin_x || next_obs_world_y < map_origin_y) {
    return;
  }

  autoware::occupancy_grid_map::utils::raytrace(
    world_x, world_y, next_obs_world_x, next_obs_world_y, map_origin_x, map_origin_y,
    map_resolution_inv, num_cells_x, num_cells_y, obstacle_value, costmap_tensor);
}

// hypha port: the launch of each kernel is a loop over its indices (the threads of upstream), in order.
void prepareTensorLaunch(
  const float * input_pointcloud, const std::size_t num_points, const std::size_t points_step,
  const std::size_t angle_bins, const std::size_t range_bins, const float min_height,
  const float max_height, const float min_angle, const float angle_increment_inv,
  const float range_resolution_inv, const Eigen::Matrix3f * rotation_map,
  const Eigen::Vector3f * translation_map, const Eigen::Matrix3f * rotation_scan,
  const Eigen::Vector3f * translation_scan, std::uint64_t * points_tensor)
{
  for (std::size_t idx = 0; idx < num_points; ++idx) {
    prepareTensorKernel(
      idx, input_pointcloud, num_points, points_step, angle_bins, range_bins, min_height,
      max_height, min_angle, angle_increment_inv, range_resolution_inv, rotation_map,
      translation_map, rotation_scan, translation_scan, points_tensor);
  }
}

void fillEmptySpaceLaunch(
  const std::uint64_t * points_tensor, const std::size_t angle_bins, const std::size_t range_bins,
  const float map_resolution_inv, const float scan_origin_x, const float scan_origin_y,
  const float map_origin_x, const float map_origin_y, const int num_cells_x, const int num_cells_y,
  std::uint8_t empty_value, std::uint8_t * costmap_tensor)
{
  for (std::size_t idx = 0; idx < angle_bins * range_bins; ++idx) {
    fillEmptySpaceKernel(
      idx, points_tensor, angle_bins, range_bins, map_resolution_inv, scan_origin_x, scan_origin_y,
      map_origin_x, map_origin_y, num_cells_x, num_cells_y, empty_value, costmap_tensor);
  }
}

void fillUnknownSpaceLaunch(
  const std::uint64_t * raw_points_tensor, const std::uint64_t * obstacle_points_tensor,
  const float distance_margin, const std::size_t angle_bins, const std::size_t range_bins,
  const float map_resolution_inv, const float scan_origin_x, const float scan_origin_y,
  const float map_origin_x, const float map_origin_y, const int num_cells_x, const int num_cells_y,
  std::uint8_t free_space_value, std::uint8_t no_information_value, std::uint8_t * costmap_tensor)
{
  for (std::size_t idx = 0; idx < angle_bins * range_bins; ++idx) {
    fillUnknownSpaceKernel(
      idx, raw_points_tensor, obstacle_points_tensor, distance_margin, angle_bins, range_bins,
      map_resolution_inv, scan_origin_x, scan_origin_y, map_origin_x, map_origin_y, num_cells_x,
      num_cells_y, free_space_value, no_information_value, costmap_tensor);
  }
}

void fillObstaclesLaunch(
  const std::uint64_t * obstacle_points_tensor, const float distance_margin,
  const std::size_t angle_bins, const std::size_t range_bins, const float map_resolution_inv,
  const float map_origin_x, const float map_origin_y, const int num_cells_x, const int num_cells_y,
  std::uint8_t obstacle_value, std::uint8_t * costmap_tensor)
{
  for (std::size_t idx = 0; idx < angle_bins * range_bins; ++idx) {
    fillObstaclesKernel(
      idx, obstacle_points_tensor, distance_margin, angle_bins, range_bins, map_resolution_inv,
      map_origin_x, map_origin_y, num_cells_x, num_cells_y, obstacle_value, costmap_tensor);
  }
}

}  // namespace costmap_2d::map_fixed
}  // namespace autoware::occupancy_grid_map
