#pragma once

// The service policy of the clusters. The clouds of the stack are on `hypha::cloudQos`, the SDK's policy of a point cloud,
// at every port of them (a cloud is sent by one node and read by another, and a topic refuses a port that names another
// policy); the clusters are one message of a size of their own.

#include <hypha/qos.h>

#include <tier4_perception_msgs/DetectedObjectsWithFeature.h>

namespace autoware_euclidean_cluster::policies {

inline constexpr hypha::Qos clusters{
    .name = "cluster_objects", .publishers = 1, .subscribers = 2, .maxDepth = 3
};

}  // namespace autoware_euclidean_cluster::policies

template <>
struct hypha::QosOf<tier4_perception_msgs::DetectedObjectsWithFeature>
{
    static constexpr hypha::Qos value = autoware_euclidean_cluster::policies::clusters;
};
