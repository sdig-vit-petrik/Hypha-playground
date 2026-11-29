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

#ifndef AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__HOST_POINTCLOUD_HPP_
#define AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__HOST_POINTCLOUD_HPP_

// hypha port: this file stands where upstream's `cuda_pointcloud.hpp` stood (UPSTREAM.md, edit 1). `CudaPointCloud2` is a PointCloud2
// whose data is on the device, copied there when the message arrives (fromROSMsgAsync); `HostPointCloud2` is the same on the host:
// the header and the layout of the message, and a copy of its data, which the transform of the height filter changes in place, as it
// changes the copy on the device.

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstdint>
#include <vector>

class HostPointCloud2 : public sensor_msgs::msg::PointCloud2
{
public:
  template <typename Cloud>
  void fromMsg(const Cloud & msg)
  {
    header = msg.header;
    fields.assign(msg.fields.begin(), msg.fields.end());
    height = msg.height;
    width = msg.width;
    is_bigendian = msg.is_bigendian;
    point_step = msg.point_step;
    row_step = msg.row_step;
    is_dense = msg.is_dense;
    data.assign(msg.data.begin(), msg.data.end());
  }

  std::size_t numPoints() const { return static_cast<std::size_t>(width) * height; }
};

#endif  // AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__HOST_POINTCLOUD_HPP_
