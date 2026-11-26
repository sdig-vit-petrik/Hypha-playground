#include <gtest/gtest.h>
#include <hypha/hypha.h>

#include <hesai_ros_driver/Firetime.h>
#include <hesai_ros_driver/LossPacket.h>
#include <hesai_ros_driver/Ptp.h>
#include <hesai_ros_driver/UdpFrame.h>
#include <hesai_ros_driver/UdpPacket.h>

// The generated types keep the field names and sizes of the upstream .msg files.

TEST(DriverMessages, FiretimeCarriesFiveHundredTwelveDoubles)
{
    hesai_ros_driver::Firetime firetime;
    EXPECT_EQ(firetime.data.size(), 512U);
}

TEST(DriverMessages, LossPacketCountsPacketsAndLosses)
{
    hesai_ros_driver::LossPacket loss;
    loss.total_packet_count = 1000U;
    loss.total_packet_loss_count = 3U;
    EXPECT_EQ(loss.total_packet_count, 1000U);
    EXPECT_EQ(loss.total_packet_loss_count, 3U);
}

TEST(DriverMessages, PtpStatusIsAByteSequence)
{
    hesai_ros_driver::Ptp ptp;
    ptp.ptp_lock_offset = 7U;
    ptp.ptp_status_size = 2U;
    ptp.ptp_status = {0x01U, 0x02U};
    EXPECT_EQ(ptp.ptp_status.size(), ptp.ptp_status_size);
}

TEST(DriverMessages, UdpFrameHoldsEachPacketWithItsSize)
{
    hesai_ros_driver::UdpPacket packet;
    packet.size = 3U;
    packet.data = {0xAAU, 0xBBU, 0xCCU};

    hesai_ros_driver::UdpFrame frame;
    frame.packets.push_back(packet);

    ASSERT_EQ(frame.packets.size(), 1U);
    EXPECT_EQ(frame.packets[0].size, frame.packets[0].data.size());
}

TEST(DriverMessages, EmptyUdpFrameHasNoPackets)
{
    hesai_ros_driver::UdpFrame frame;
    EXPECT_TRUE(frame.packets.empty());
}
