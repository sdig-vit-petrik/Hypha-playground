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

#ifndef SANITY_CHECK_HPP_
#define SANITY_CHECK_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>

// hypha port: a received cloud is read in place, as a view (Hypha #255): each function is a template over the type that
// holds the cloud, a message or a view, instantiated in sanity_check.cpp.
#include <hypha/view.h>

namespace autoware::ground_filter
{
/** \brief Return whether the input PointCloud2 data has the same layout than PointXYZI. That is to
 * say whether you can memcpy from the PointCloud2 data buffer to a PointXYZI */
template <typename Cloud>
bool is_data_layout_compatible_with_point_xyzi(const Cloud & input);

/** \brief Return whether the input PointCloud2 data has the same layout than PointXYZIRC. That is
 * to say whether you can memcpy from the PointCloud2 data buffer to a PointXYZIRC */
template <typename Cloud>
bool is_data_layout_compatible_with_point_xyzirc(const Cloud & input);

/** \brief Return whether the input PointCloud2 data has the same layout than PointXYZIRADRT. That
 * is to say whether you can memcpy from the PointCloud2 data buffer to a PointXYZIRADRT */
template <typename Cloud>
bool is_data_layout_compatible_with_point_xyziradrt(const Cloud & input);

/** \brief Return whether the input PointCloud2 data has the same layout than PointXYZIRCAEDT. That
 * is to say whether you can memcpy from the PointCloud2 data buffer to a PointXYZIRCAEDT */
template <typename Cloud>
bool is_data_layout_compatible_with_point_xyzircaedt(const Cloud & input);

}  // namespace autoware::ground_filter

#endif  // SANITY_CHECK_HPP_
