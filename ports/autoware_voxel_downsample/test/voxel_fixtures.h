#pragma once

// The clouds of the node's tests: the layout of the upstream test (x, y, z, intensity UINT8,
// return_type UINT8, channel UINT16; a point of 16 bytes) and the core run directly, to compare
// with what the node sends.

#include "autoware_voxel_downsample/qos.h"
#include "voxel_grid_downsample_filter/voxel_grid_downsample_filter.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <array>
#include <cstdint>
#include <expected>
#include <memory>
#include <string>
#include <vector>

namespace voxel_fixtures {

using PointCloud2 = sensor_msgs::PointCloud2;

/// A cloud of @p points (x, y, z, intensity), stamped 20 s, frame "sensor_frame".
inline PointCloud2 makeCloud(const std::vector<std::array<float, 4>>& points)
{
    PointCloud2 cloud;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
        6, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
        sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
        "intensity", 1, sensor_msgs::msg::PointField::UINT8, "return_type", 1,
        sensor_msgs::msg::PointField::UINT8, "channel", 1, sensor_msgs::msg::PointField::UINT16);
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float>    iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float>    iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float>    iter_z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t>  iter_intensity(cloud, "intensity");
    sensor_msgs::PointCloud2Iterator<uint8_t>  iter_return_type(cloud, "return_type");
    sensor_msgs::PointCloud2Iterator<uint16_t> iter_channel(cloud, "channel");
    for (const auto& point : points) {
        *iter_x = point[0];
        *iter_y = point[1];
        *iter_z = point[2];
        *iter_intensity = static_cast<uint8_t>(point[3]);
        *iter_return_type = 7U;
        *iter_channel = 9U;
        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_intensity;
        ++iter_return_type;
        ++iter_channel;
    }
    cloud.header.frame_id = "sensor_frame";
    cloud.header.stamp.secs = 20;
    cloud.height = 1;
    cloud.is_dense = true;
    return cloud;
}

/// The core with the voxel sizes of the test's TOML (1.5 m), run on @p cloud.
inline std::expected<PointCloud2, std::string> filterDirectly(const PointCloud2& cloud)
{
    autoware::downsample_filters::VoxelGridDownsampleFilter core({1.5F, 1.5F, 1.5F});
    return core.filter(std::make_shared<const PointCloud2>(cloud));
}

}  // namespace voxel_fixtures
