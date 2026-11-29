#pragma once

// The service policy of the filter's clouds. The input and the output are the same type, so the policy is declared once
// and both ends include this header. Sized as the clouds of autoware_voxel_downsample.

#include <hypha/qos.h>

#include <sensor_msgs/PointCloud2.h>

namespace autoware_ground_filter::policies {

inline constexpr hypha::Qos cloud{
    .name = "ground_filter_cloud", .publishers = 1, .subscribers = 2, .maxDepth = 3
};

}  // namespace autoware_ground_filter::policies

template <>
struct hypha::QosOf<sensor_msgs::PointCloud2>
{
    static constexpr hypha::Qos value = autoware_ground_filter::policies::cloud;
};
