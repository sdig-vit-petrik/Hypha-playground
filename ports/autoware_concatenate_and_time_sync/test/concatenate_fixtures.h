#pragma once

// The clouds of the tests of the node: in the layout of PointXYZIRC (x, y, z, intensity, return_type, channel), as the node requires.

#include <hypha/hypha.h>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <array>
#include <string>
#include <vector>

namespace concatenate_fixtures {

using PointCloud2 = sensor_msgs::PointCloud2;
using Points = std::vector<std::array<float, 3>>;

inline hypha_msgs::RosTime stamp(double seconds)
{
    return hypha::rosTimeFromSeconds(seconds);
}

// a cloud of the layout of PointXYZIRC (x, y, z, intensity, return_type, channel), as the node requires
inline PointCloud2 makeCloud(const Points& points, const std::string& frame, double seconds)
{
    PointCloud2 cloud;
    cloud.header.frame_id = frame;
    cloud.header.stamp = stamp(seconds);
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(6, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1, sensor_msgs::PointField::FLOAT32, "z", 1,
                                  sensor_msgs::PointField::FLOAT32, "intensity", 1, sensor_msgs::PointField::UINT8, "return_type", 1,
                                  sensor_msgs::PointField::UINT8, "channel", 1, sensor_msgs::PointField::UINT16);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const auto& point : points) {
        *x = point[0];
        *y = point[1];
        *z = point[2];
        ++x;
        ++y;
        ++z;
    }
    return cloud;
}

inline Points pointsOf(const PointCloud2& cloud)
{
    Points points;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
        points.push_back({*x, *y, *z});
    }
    return points;
}

}  // namespace concatenate_fixtures
