// Copyright 2026 TIER IV, Inc.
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

#ifndef VOXEL_GRID_DOWNSAMPLE_FILTER__VOXEL_GRID_DOWNSAMPLE_FILTER_HPP_
#define VOXEL_GRID_DOWNSAMPLE_FILTER__VOXEL_GRID_DOWNSAMPLE_FILTER_HPP_

#include "faster_voxel_grid_downsample_filter.hpp"

// hypha port: std::expected for tl::expected (C++23; tl_expected is not installed here).
#include <expected>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <hypha/view.h>

#include <cstddef>
#include <mutex>
#include <span>
#include <string>

namespace autoware::downsample_filters
{
class VoxelGridDownsampleFilter
{
public:
  using PointCloud2 = sensor_msgs::msg::PointCloud2;
  // hypha port: a view of the received cloud, read in place; a ConstSharedPtr converts to it.
  using PointCloud2ConstPtr = hypha::ViewPtr<sensor_msgs::msg::PointCloud2>;

  struct Parameters
  {
    float voxel_size_x;
    float voxel_size_y;
    float voxel_size_z;
  };

  explicit VoxelGridDownsampleFilter(const Parameters & parameters);

  // hypha port: std::expected for tl::expected.
  std::expected<PointCloud2, std::string> filter(const PointCloud2ConstPtr & input);
  // hypha port: the filtered cloud into `output`, its points into `data` (a loan's bytes, at
  // least the input's) when it is given.
  std::expected<void, std::string> filter(
    const PointCloud2ConstPtr & input, PointCloud2 & output, std::span<std::byte> data);

private:
  FasterVoxelGridDownsampleFilter faster_voxel_filter_;
  Parameters parameters_;
  std::mutex mutex_;
};
}  // namespace autoware::downsample_filters

#endif  // VOXEL_GRID_DOWNSAMPLE_FILTER__VOXEL_GRID_DOWNSAMPLE_FILTER_HPP_
