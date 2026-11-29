#pragma once

// The service policies of the driver's topics. Every node that publishes or subscribes one of
// these types declares them: include this header, so either end may start first.

#include <hypha/qos.h>

#include <hesai_ros_driver/UdpPacket.h>
#include <sensor_msgs/Imu.h>

namespace hesai_lidar::policies {

// The ROS node queued 200 IMU samples for a pcap source (queue_size, source_driver_ros1.hpp:135).
inline constexpr hypha::Qos imu{
    .name = "hesai_imu", .publishers = 1, .subscribers = 4, .maxDepth = 200, .initialPayload = 512
};

// One message for each packet of the lidar: 2500 a second from a PandarXT-32, and a whole frame
// of 250 at once when a pcap is played. The queue holds a frame.
inline constexpr hypha::Qos packet{
    .name = "hesai_packet", .publishers = 1, .subscribers = 4, .maxDepth = 512, .initialPayload = 1280
};

}  // namespace hesai_lidar::policies

template <>
struct hypha::QosOf<sensor_msgs::Imu>
{
    static constexpr hypha::Qos value = hesai_lidar::policies::imu;
};

template <>
struct hypha::QosOf<hesai_ros_driver::UdpPacket>
{
    static constexpr hypha::Qos value = hesai_lidar::policies::packet;
};
