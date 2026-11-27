#pragma once

// The service policies of the node's topics. Every node that publishes or subscribes one of
// these types declares them: include this header, so either end may start first.

#include <hypha/qos.h>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

namespace arena_camera::policies {

// An image is megabytes (5 MP are 5 MB as mono8 and 15 MB as rgb8), and the pool of its
// publisher holds a queue of this depth for every subscriber the policy admits: with the
// three reserved observer slots, (2 + 3) x (2 + 2) + 1 + 2 loans = 23 slots. The largest image
// is named by the publisher: `image_max_bytes` in the parameter file. ROS 1's queue held one.
inline constexpr hypha::Qos image{.name = "arena_image", .publishers = 1, .subscribers = 2, .maxDepth = 2};

// A CameraInfo is a few hundred bytes with its matrices: it keeps the pool of its topic small.
inline constexpr hypha::Qos camera_info{
    .name = "arena_camera_info", .publishers = 1, .subscribers = 4, .maxDepth = 2, .initialPayload = 1024
};

}  // namespace arena_camera::policies

template <>
struct hypha::QosOf<sensor_msgs::Image>
{
    static constexpr hypha::Qos value = arena_camera::policies::image;
};

template <>
struct hypha::QosOf<sensor_msgs::CameraInfo>
{
    static constexpr hypha::Qos value = arena_camera::policies::camera_info;
};
