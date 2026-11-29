#pragma once

// The service policy of the filter's clouds. The input and the output are the same type, so
// the policy is declared once and both ends include this header.

#include <hypha/qos.h>

#include <sensor_msgs/PointCloud2.h>

namespace autoware_voxel_downsample::policies {

// The clouds of the filter. A cloud is megabytes (100,000 points of 16 bytes are 1.6 MB), and
// the pool holds a queue of depth 3 for each subscriber the policy admits: the largest queue the
// node may ask for is max_queue_size, which the TOML file limits to 3. The largest output is named
// by the publisher: `cloud_max_bytes` in the parameter file. Sized as the hesai cloud policy.
// The SDK's policy of a point cloud, the same at every cloud port of the stack: a topic refuses a port that names another
// policy, so nodes that read each other's clouds (systems/autoware) have to agree.
inline constexpr hypha::Qos cloud = hypha::cloudQos;

}  // namespace autoware_voxel_downsample::policies

template <>
struct hypha::QosOf<sensor_msgs::PointCloud2>
{
    static constexpr hypha::Qos value = autoware_voxel_downsample::policies::cloud;
};
