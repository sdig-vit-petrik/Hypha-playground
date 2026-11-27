#pragma once

// The service policies of the driver's topics. Every node that publishes or subscribes one of
// these types declares them: include this header, so either end may start first.

#include <hypha/qos.h>

#include <livox_ros_driver2/CustomMsg.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

namespace livox_hap::policies {

// A frame of the HAP is 45,000 points at 10 Hz: 1.2 MB as a cloud, 0.9 MB as a custom message.
// The pool of the publisher holds a queue of this depth for every subscriber the policy admits;
// the largest frame is named by the publisher: `max_points_per_frame` in the parameter file.
inline constexpr hypha::Qos cloud{
    .name = "livox_cloud", .publishers = 1, .subscribers = 2, .maxDepth = 3
};

// The ROS node queued 256 samples of the 200 Hz IMU (queue_size, lddc.cpp:GetCurrentImuPublisher).
inline constexpr hypha::Qos imu{
    .name = "livox_imu", .publishers = 1, .subscribers = 4, .maxDepth = 256, .initialPayload = 512
};

}  // namespace livox_hap::policies

template <>
struct hypha::QosOf<sensor_msgs::PointCloud2>
{
    static constexpr hypha::Qos value = livox_hap::policies::cloud;
};

template <>
struct hypha::QosOf<livox_ros_driver2::CustomMsg>
{
    static constexpr hypha::Qos value = livox_hap::policies::cloud;
};

template <>
struct hypha::QosOf<sensor_msgs::Imu>
{
    static constexpr hypha::Qos value = livox_hap::policies::imu;
};
