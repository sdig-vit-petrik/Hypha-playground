#pragma once

// The service policy of the filter's clouds. The input and the output are the same type, so the policy is declared
// once and both ends include this header. Sized as the clouds of autoware_voxel_downsample.

#include <hypha/qos.h>

#include <sensor_msgs/PointCloud2.h>

namespace autoware_crop_box_filter::policies {

// A cloud is megabytes, and the pool holds a queue of depth 3 for each subscriber the policy admits: the largest
// queue the node may ask for is max_queue_size, which the parameter file limits to 3. The largest output is named
// by the publisher: `cloud_max_bytes`.
inline constexpr hypha::Qos cloud{
    .name = "crop_box_cloud", .publishers = 1, .subscribers = 2, .maxDepth = 3
};

}  // namespace autoware_crop_box_filter::policies

template <>
struct hypha::QosOf<sensor_msgs::PointCloud2>
{
    static constexpr hypha::Qos value = autoware_crop_box_filter::policies::cloud;
};
