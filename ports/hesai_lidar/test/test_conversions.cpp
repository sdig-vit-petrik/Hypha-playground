// The conversions of the vendor SDK's data into messages (src/to_ros_msg.cpp), on data made up in
// the test. The upstream node has no tests of them; the cases check each field of each message.
// The point cloud of a whole capture is checked on a bus, in test_driver.cpp.

#include <gtest/gtest.h>

#include "hesai_lidar/to_ros_msg.h"

#include <cstring>

namespace {

using namespace hesai::lidar;
using hesai_lidar::ToRosMsg;

// 19 January 2038 03:14:08, the first second the ROS 1 time of the upstream node cannot hold.
constexpr double kAfterRos1Time = 2'147'483'648.0;

UdpPacket packetOf(uint8_t first, uint16_t length)
{
    std::vector<uint8_t> bytes(length);
    for (uint16_t index = 0; index < length; ++index) {
        bytes[index] = static_cast<uint8_t>(first + index);
    }
    return UdpPacket(bytes.data(), length);
}

}  // namespace

TEST(ToRosMsg, PointCloudHasTheFieldsOfThePointsInOrder)
{
    LidarDecodedFrame<LidarPointXYZIRT> frame;
    frame.points_num = 2;
    frame.packet_num = 1;
    frame.frame_start_timestamp = 1'700'000'000.5;
    frame.points[0] = LidarPointXYZIRT{1.0F, 2.0F, 3.0F, 200, 7, 1'700'000'000.5};
    frame.points[1] = LidarPointXYZIRT{-1.0F, -2.0F, -3.0F, 9, 31, 1'700'000'000.75};

    const sensor_msgs::PointCloud2 cloud = ToRosMsg(frame, "lidar");

    EXPECT_EQ(cloud.width, 2U);
    EXPECT_EQ(cloud.height, 1U);
    EXPECT_EQ(cloud.point_step, 26U);
    EXPECT_EQ(cloud.row_step, 52U);
    ASSERT_EQ(cloud.data.size(), 52U);
    EXPECT_EQ(cloud.header.frame_id, "lidar");
    EXPECT_EQ(cloud.header.stamp.secs, 1'700'000'000U);
    EXPECT_EQ(cloud.header.stamp.nsecs, 500'000'000U);
    float    x = 0.0F;
    float    intensity = 0.0F;
    uint16_t ring = 0;
    double   timestamp = 0.0;
    std::memcpy(&x, &cloud.data[26], 4);
    std::memcpy(&intensity, &cloud.data[26 + 12], 4);
    std::memcpy(&ring, &cloud.data[26 + 16], 2);
    std::memcpy(&timestamp, &cloud.data[26 + 18], 8);
    EXPECT_EQ(x, -1.0F);
    EXPECT_EQ(intensity, 9.0F);
    EXPECT_EQ(ring, 31U);
    EXPECT_EQ(timestamp, 1'700'000'000.75);
}

TEST(ToRosMsg, PointCloudAfterTheRos1TimeKeepsNoStamp)
{
    LidarDecodedFrame<LidarPointXYZIRT> frame;
    frame.frame_start_timestamp = kAfterRos1Time;

    const sensor_msgs::PointCloud2 cloud = ToRosMsg(frame, "lidar");

    EXPECT_EQ(cloud.header.stamp, hypha_msgs::RosTime{});
}

TEST(ToRosMsg, ImuCarriesAccelerationAndAngularVelocityAsTheSdkGaveThem)
{
    LidarImuData imu;
    imu.timestamp = 1'700'000'001.25;
    imu.imu_accel_x = 0.5;
    imu.imu_accel_y = -0.25;
    imu.imu_accel_z = 1.0;
    imu.imu_ang_vel_x = 0.125;
    imu.imu_ang_vel_y = -0.0625;
    imu.imu_ang_vel_z = 2.0;

    const sensor_msgs::Imu message = ToRosMsg(imu, "lidar");

    EXPECT_EQ(message.header.frame_id, "lidar");
    EXPECT_EQ(message.header.stamp.secs, 1'700'000'001U);
    // hypha::Time::fromSeconds multiplies the epoch seconds by 1e9 in a double, which has 256 ns
    // steps at this size: the stamp is within 256 ns (report: "Time::fromSeconds loses ...").
    EXPECT_NEAR(static_cast<double>(message.header.stamp.nsecs), 250'000'000.0, 256.0);
    EXPECT_EQ(message.linear_acceleration.x, 0.5);
    EXPECT_EQ(message.linear_acceleration.y, -0.25);
    EXPECT_EQ(message.linear_acceleration.z, 1.0);
    EXPECT_EQ(message.angular_velocity.x, 0.125);
    EXPECT_EQ(message.angular_velocity.y, -0.0625);
    EXPECT_EQ(message.angular_velocity.z, 2.0);
}

TEST(ToRosMsg, ImuAfterTheRos1TimeKeepsNoStamp)
{
    LidarImuData imu;
    imu.timestamp = kAfterRos1Time;

    EXPECT_EQ(ToRosMsg(imu, "lidar").header.stamp, hypha_msgs::RosTime{});
}

TEST(ToRosMsg, PacketLossCarriesBothCounts)
{
    const hesai_ros_driver::LossPacket loss = ToRosMsg(uint32_t{1000}, uint32_t{3});

    EXPECT_EQ(loss.total_packet_count, 1000U);
    EXPECT_EQ(loss.total_packet_loss_count, 3U);
}

TEST(ToRosMsg, PtpCarriesTheLockOffsetAndTheStatusBytes)
{
    const hesai_ros_driver::Ptp ptp = ToRosMsg(uint8_t{7}, u8Array_t{1, 2, 3});

    EXPECT_EQ(ptp.ptp_lock_offset, 7U);
    EXPECT_EQ(ptp.ptp_status_size, 3U);
    EXPECT_EQ(ptp.ptp_status, (std::vector<uint8_t>{1, 2, 3}));
}

TEST(ToRosMsg, CorrectionCarriesTheBytesOfTheString)
{
    const std_msgs::UInt8MultiArray correction = ToRosMsg(u8Array_t{9, 8, 7, 6});

    EXPECT_EQ(correction.data, (std::vector<uint8_t>{9, 8, 7, 6}));
}

TEST(ToRosMsg, AnEmptyCorrectionIsAnEmptyMessage)
{
    EXPECT_TRUE(ToRosMsg(u8Array_t{}).data.empty());
}

TEST(ToRosMsg, PacketKeepsItsLengthItsBytesAndItsTime)
{
    const hesai_ros_driver::UdpPacket packet = ToRosMsg(packetOf(10, 5), 1'700'000'002.5);

    EXPECT_EQ(packet.size, 5U);
    EXPECT_EQ(packet.data, (std::vector<uint8_t>{10, 11, 12, 13, 14}));
    EXPECT_EQ(packet.stamp.secs, 1'700'000'002U);
    EXPECT_EQ(packet.stamp.nsecs, 500'000'000U);
}

TEST(ToRosMsg, FrameOfPacketsKeepsTheirOrderAndTheFrameStamp)
{
    const UdpFrame_t frame = {packetOf(1, 3), packetOf(100, 2)};

    const hesai_ros_driver::UdpFrame message = ToRosMsg(frame, 1'700'000'003.0, "lidar");

    ASSERT_EQ(message.packets.size(), 2U);
    EXPECT_EQ(message.packets[0].data, (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(message.packets[1].data, (std::vector<uint8_t>{100, 101}));
    EXPECT_EQ(message.packets[1].size, 2U);
    EXPECT_EQ(message.header.frame_id, "lidar");
    EXPECT_EQ(message.header.stamp.secs, 1'700'000'003U);
}

TEST(ToRosMsg, FrameAfterTheRos1TimeKeepsNoStamp)
{
    EXPECT_EQ(ToRosMsg(UdpFrame_t{}, kAfterRos1Time, "lidar").header.stamp, hypha_msgs::RosTime{});
}
