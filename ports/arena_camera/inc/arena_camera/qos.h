#pragma once

// The service policies of the node's topics. Every node that publishes or subscribes one of
// these types declares them: include this header, so either end may start first.

#include <hypha/qos.h>

#include <sensor_msgs/CameraInfo.h>

namespace arena_camera::policies {

// A CameraInfo is a few hundred bytes with its matrices: it keeps the pool of its topic small.
inline constexpr hypha::Qos camera_info{
    .name = "arena_camera_info", .publishers = 1, .subscribers = 4, .maxDepth = 2, .initialPayload = 1024
};

}  // namespace arena_camera::policies

template <>
struct hypha::QosOf<sensor_msgs::CameraInfo>
{
    static constexpr hypha::Qos value = arena_camera::policies::camera_info;
};
