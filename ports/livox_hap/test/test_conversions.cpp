// The layer below the SDK: the packets of the lidar as the SDK's callback hands them over, into
// frames, and the frames and IMU samples into messages. No network, no node, no SDK thread.
// The first six cases are the point conversions and the framing of pub_handler.cpp.

#include "livox_hap/driver_config.h"
#include "livox_hap/lidar_pub_handler.h"
#include "livox_hap/to_ros_msg.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>
#include <vector>

#include "stream_formulas.h"

using namespace livox_hap;
using livox_hap::stream::pointOf;

namespace {

constexpr uint64_t kBaseNs = stream::kStartNs;
constexpr uint64_t kPacketNs = stream::kPacketNs;
constexpr int      kPoints = stream::kPointsPerPacket;
constexpr uint16_t kTimeInterval = kPacketNs / 100;      // wiki 2.1: in 0.1 us

const ExtParameter kNoExtrinsic{0.0F, 0.0F, 0.0F, 0, 0, 0};

// The bytes of a packet of the lidar (wiki 2.1), as the SDK's callback gets them.
class WirePacket
{
  public:
    WirePacket(uint8_t dataType, uint16_t dots, uint8_t timeType, uint64_t stampNs, size_t pointBytes)
        : bytes_(sizeof(LivoxLidarEthernetPacket) - 1 + dots * pointBytes, 0)
    {
        packet().version = 0;
        packet().length = static_cast<uint16_t>(bytes_.size());
        packet().time_interval = kTimeInterval;
        packet().dot_num = dots;
        packet().data_type = dataType;
        packet().time_type = timeType;
        std::memcpy(packet().timestamp, &stampNs, sizeof(stampNs));
    }

    LivoxLidarEthernetPacket& packet()
    {
        return *reinterpret_cast<LivoxLidarEthernetPacket*>(bytes_.data());
    }

    uint8_t* data()
    {
        return packet().data;
    }

  private:
    std::vector<uint8_t> bytes_;
};

RawPacket highPacket(uint64_t number, uint8_t timeType = kTimestampTypeGptpOrPtp)
{
    WirePacket wire(kLivoxLidarCartesianCoordinateHighData, kPoints, timeType, kBaseNs + number * kPacketNs,
                    sizeof(LivoxLidarCartesianHighRawPoint));
    auto*      points = reinterpret_cast<LivoxLidarCartesianHighRawPoint*>(wire.data());
    for (int dot = 0; dot < kPoints; ++dot) {
        const uint64_t g = number * kPoints + static_cast<uint64_t>(dot);
        const stream::PointMm mm = pointOf(g);
        points[dot] = {mm.x, mm.y, mm.z, mm.reflectivity, mm.tag};
    }
    return *ToRawPacket(wire.packet());
}

RawPacket lowPacket(uint64_t number)
{
    WirePacket wire(kLivoxLidarCartesianCoordinateLowData, kPoints, kTimestampTypeGptpOrPtp, kBaseNs + number * kPacketNs,
                    sizeof(LivoxLidarCartesianLowRawPoint));
    auto*      points = reinterpret_cast<LivoxLidarCartesianLowRawPoint*>(wire.data());
    for (int dot = 0; dot < kPoints; ++dot) {
        const uint64_t g = number * kPoints + static_cast<uint64_t>(dot);
        const stream::PointMm mm = pointOf(g);
        points[dot] = {static_cast<int16_t>(mm.x / 10), static_cast<int16_t>(mm.y / 10), static_cast<int16_t>(mm.z / 10),
                       mm.reflectivity, mm.tag};
    }
    return *ToRawPacket(wire.packet());
}

// The packets from the first one until the handler has a frame; how many it took is @p packets.
std::optional<PointFrame> frameOf(LidarPubHandler& handler, uint64_t first, uint64_t& packets, bool low = false)
{
    for (packets = 1;; ++packets) {
        handler.PointCloudProcess(low ? lowPacket(first + packets - 1) : highPacket(first + packets - 1));
        if (std::optional<PointFrame> frame = handler.CheckTimer(); frame.has_value()) {
            return frame;
        }
        if (packets > 2000) {
            return std::nullopt;
        }
    }
}

}  // namespace

// A packet of 96 points of the high data type: millimeters become meters, the line is the index in
// the packet modulo the 6 lines of the HAP, each point is a packet interval's 96th later.
TEST(PointConversion, HighPointsAreMetersWithTheirTagLineAndTime)
{
    LidarPubHandler handler(kNoExtrinsic, 10.0);
    uint64_t        packets = 0;
    const auto      frame = frameOf(handler, 0, packets);

    ASSERT_TRUE(frame.has_value());
    ASSERT_EQ(frame->points.size(), packets * kPoints);
    for (std::size_t index = 0; index < frame->points.size(); ++index) {
        const PointXyzlt point = frame->points[index];
        const stream::PointMm mm = pointOf(index);
        ASSERT_EQ(point.x, static_cast<float>(mm.x / 1000.0)) << index;
        ASSERT_EQ(point.y, static_cast<float>(mm.y / 1000.0)) << index;
        ASSERT_EQ(point.z, static_cast<float>(mm.z / 1000.0)) << index;
        ASSERT_EQ(point.intensity, static_cast<float>(index % 251)) << index;
        ASSERT_EQ(point.tag, index % 7) << index;
        ASSERT_EQ(point.line, index % kLineNumberHAP) << index;
        // 2124 x 0.1 us over 96 points, as the SDK's callback divides it: 2212 ns a point.
        ASSERT_EQ(point.offset_time, kBaseNs + (index / kPoints) * kPacketNs + (index % kPoints) * 2212) << index;
    }
}

TEST(PointConversion, LowPointsAreCentimetersAsMeters)
{
    LidarPubHandler handler(kNoExtrinsic, 10.0);
    uint64_t        packets = 0;
    const auto      frame = frameOf(handler, 0, packets, true);

    ASSERT_TRUE(frame.has_value());
    for (std::size_t index = 0; index < frame->points.size(); ++index) {
        const stream::PointMm mm = pointOf(index);
        ASSERT_EQ(frame->points[index].x, static_cast<float>((mm.x / 10) / 100.0)) << index;
        ASSERT_EQ(frame->points[index].y, static_cast<float>((mm.y / 10) / 100.0)) << index;
        ASSERT_EQ(frame->points[index].z, static_cast<float>((mm.z / 10) / 100.0)) << index;
    }
}

// The extrinsic of the configuration: yaw 90 degrees turns (1, 0, 0) into (0, 1, 0), then the
// translation of 500 mm along x, 20 mm along y and -30 mm along z.
TEST(PointConversion, TheExtrinsicRotatesThePointsAndTranslatesThem)
{
    const ExtParameter extrinsic{0.0F, 0.0F, 90.0F, 500, 20, -30};
    LidarPubHandler    handler(extrinsic, 10.0);
    WirePacket         wire(kLivoxLidarCartesianCoordinateHighData, 1, kTimestampTypeGptpOrPtp, kBaseNs + 200'000'000,
                            sizeof(LivoxLidarCartesianHighRawPoint));
    *reinterpret_cast<LivoxLidarCartesianHighRawPoint*>(wire.data()) = {1000, 0, 0, 10, 0};
    handler.PointCloudProcess(*ToRawPacket(wire.packet()));

    // A frame needs the stamp of its last point on a 100 ms line, 99 ms after its first: a second
    // packet 100 ms later.
    WirePacket second(kLivoxLidarCartesianCoordinateHighData, 1, kTimestampTypeGptpOrPtp, kBaseNs + 300'000'000,
                      sizeof(LivoxLidarCartesianHighRawPoint));
    handler.PointCloudProcess(*ToRawPacket(second.packet()));
    const auto frame = handler.CheckTimer();

    ASSERT_TRUE(frame.has_value());
    ASSERT_EQ(frame->points.size(), 2U);
    EXPECT_NEAR(frame->points[0].x, 0.5F, 1e-6);
    EXPECT_NEAR(frame->points[0].y, 1.02F, 1e-6);
    EXPECT_NEAR(frame->points[0].z, -0.03F, 1e-6);
}

// The extrinsic is in the unit of the data: millimeters, or for the low data type centimeters.
TEST(PointConversion, TheTranslationOfLowDataIsInCentimeters)
{
    LidarConfig config{};
    config.extrinsic_param = ExtParameter{1.0F, 2.0F, 3.0F, 100, -200, 305};
    EXPECT_EQ(extrinsicOf(config).x, 100);
    config.pcl_data_type = 2;
    const ExtParameter low = extrinsicOf(config);
    EXPECT_EQ(low.x, 10);
    EXPECT_EQ(low.y, -20);
    EXPECT_EQ(low.z, 30);
    EXPECT_EQ(low.yaw, 3.0F);
}

// With a synchronised clock a frame ends at the first packet whose last point is on a 100 ms line
// (its whole millisecond), when the frame is at least 99 ms long: at 452 kHz that is 471 packets,
// then 471 and so on, and no point is in two frames or none.
TEST(Framing, SynchronisedFramesEndOnTheTenthOfASecondAndLoseNoPoint)
{
    LidarPubHandler handler(kNoExtrinsic, 10.0);
    uint64_t        next = 0;
    uint64_t        pointsInFrames = 0;
    for (int frameNumber = 0; frameNumber < 5; ++frameNumber) {
        uint64_t   packets = 0;
        const auto frame = frameOf(handler, next, packets);
        ASSERT_TRUE(frame.has_value());
        EXPECT_EQ(frame->base_time, kBaseNs + next * kPacketNs) << frameNumber;
        EXPECT_EQ(frame->points.size(), packets * kPoints) << frameNumber;
        const uint64_t lastPointMs = (frame->points.back().offset_time) / 1'000'000;
        EXPECT_EQ(lastPointMs % 100, 0U) << frameNumber;
        EXPECT_GE(packets, 470U);
        EXPECT_LE(packets, 472U);
        next += packets;
        pointsInFrames += frame->points.size();
    }
    EXPECT_EQ(pointsInFrames, next * kPoints);
}

// Without synchronisation the frame is cut by the clock of the host: no frame before a period has
// passed, then the points of the period.
TEST(Framing, UnsynchronisedFramesAreCutByTheClockOfTheHost)
{
    LidarPubHandler handler(kNoExtrinsic, 100.0);  // a period of 10 ms
    handler.PointCloudProcess(highPacket(0, kTimestampTypeNoSync));
    EXPECT_FALSE(handler.CheckTimer().has_value());  // the first call only starts the period
    handler.PointCloudProcess(highPacket(1, kTimestampTypeNoSync));
    EXPECT_FALSE(handler.CheckTimer().has_value());
    std::this_thread::sleep_for(std::chrono::milliseconds(12));
    handler.PointCloudProcess(highPacket(2, kTimestampTypeNoSync));
    const auto frame = handler.CheckTimer();

    ASSERT_TRUE(frame.has_value());
    EXPECT_EQ(frame->points.size(), 3U * kPoints);
    EXPECT_FALSE(handler.CheckTimer().has_value());
}

// A packet that cannot be read is not a crash of the node: one with no point, one shorter than its
// header, one with fewer bytes than its points.
TEST(Framing, ABadPacketIsDroppedAndTheNextOneStillCounts)
{
    WirePacket empty(kLivoxLidarCartesianCoordinateHighData, 0, kTimestampTypeGptpOrPtp, kBaseNs, 14);
    EXPECT_FALSE(ToRawPacket(empty.packet()).has_value());

    WirePacket truncated(kLivoxLidarCartesianCoordinateHighData, kPoints, kTimestampTypeGptpOrPtp, kBaseNs, 14);
    truncated.packet().length = 20;
    EXPECT_FALSE(ToRawPacket(truncated.packet()).has_value());

    LidarPubHandler handler(kNoExtrinsic, 10.0);
    RawPacket       short_ = highPacket(0);
    short_.raw_data.resize(short_.raw_data.size() / 2);
    handler.PointCloudProcess(short_);
    uint64_t   packets = 0;
    const auto frame = frameOf(handler, 1, packets);
    ASSERT_TRUE(frame.has_value());
    EXPECT_EQ(frame->points.size(), packets * kPoints);
}

TEST(Messages, ACloudHasTheSevenFieldsOfTheUpstreamNodeAndExactStamps)
{
    LidarPubHandler handler(kNoExtrinsic, 10.0);
    uint64_t        packets = 0;
    const PointFrame frame = *frameOf(handler, 0, packets);
    const sensor_msgs::PointCloud2 cloud = ToPointCloud2(frame, "livox_frame");

    EXPECT_EQ(cloud.header.frame_id, "livox_frame");
    EXPECT_EQ(cloud.header.stamp.secs, 1'700'000'000U);
    EXPECT_EQ(cloud.header.stamp.nsecs, 0U);
    EXPECT_EQ(cloud.height, 1U);
    EXPECT_EQ(cloud.width, frame.points.size());
    EXPECT_EQ(cloud.point_step, 26U);
    EXPECT_EQ(cloud.row_step, cloud.width * 26U);
    EXPECT_EQ(cloud.data.size(), frame.points.size() * 26U);
    EXPECT_FALSE(cloud.is_bigendian);
    EXPECT_TRUE(cloud.is_dense);
    struct Expected
    {
        const char* name;
        uint32_t    offset;
        uint8_t     datatype;
    };
    const std::vector<Expected> expected = {
        {"x", 0, sensor_msgs::PointField::FLOAT32},       {"y", 4, sensor_msgs::PointField::FLOAT32},
        {"z", 8, sensor_msgs::PointField::FLOAT32},       {"intensity", 12, sensor_msgs::PointField::FLOAT32},
        {"tag", 16, sensor_msgs::PointField::UINT8},      {"line", 17, sensor_msgs::PointField::UINT8},
        {"timestamp", 18, sensor_msgs::PointField::FLOAT64}};
    ASSERT_EQ(cloud.fields.size(), expected.size());
    for (std::size_t index = 0; index < expected.size(); ++index) {
        EXPECT_EQ(cloud.fields[index].name, expected[index].name);
        EXPECT_EQ(cloud.fields[index].offset, expected[index].offset);
        EXPECT_EQ(cloud.fields[index].datatype, expected[index].datatype);
        EXPECT_EQ(cloud.fields[index].count, 1U);
    }
    const PointXyzlt& last = frame.points.back();
    LivoxPointXyzrtlt point;
    std::memcpy(&point, cloud.data.data() + (frame.points.size() - 1) * 26, 26);
    EXPECT_EQ(point.x, last.x);
    EXPECT_EQ(point.reflectivity, last.intensity);
    EXPECT_EQ(point.tag, last.tag);
    EXPECT_EQ(point.line, last.line);
    EXPECT_EQ(point.timestamp, static_cast<double>(last.offset_time));
}

TEST(Messages, ACustomMessageHasOffsetTimesFromItsTimebase)
{
    LidarPubHandler handler(kNoExtrinsic, 10.0);
    uint64_t        packets = 0;
    const PointFrame frame = *frameOf(handler, 3, packets);
    const livox_ros_driver2::CustomMsg message = ToCustomMsg(frame, 0x0200007F, "livox_frame");

    EXPECT_EQ(message.timebase, kBaseNs + 3 * kPacketNs);
    EXPECT_EQ(message.point_num, frame.points.size());
    EXPECT_EQ(message.lidar_id, 0x7F);
    ASSERT_EQ(message.points.size(), frame.points.size());
    EXPECT_EQ(message.points[0].offset_time, 0U);
    EXPECT_EQ(message.points[96].offset_time, kPacketNs);
    EXPECT_EQ(message.points[5].line, 5);
    EXPECT_EQ(message.points[5].x, frame.points[5].x);
    EXPECT_EQ(message.header.stamp.nsecs, (kBaseNs + 3 * kPacketNs) % 1'000'000'000);
}

TEST(Messages, AnImuSampleIsCopiedWithItsStamp)
{
    WirePacket wire(kLivoxLidarImuData, 1, kTimestampTypeGptpOrPtp, kBaseNs + 5'000'000, sizeof(LivoxLidarImuRawPoint));
    *reinterpret_cast<LivoxLidarImuRawPoint*>(wire.data()) = {0.1F, 0.2F, 0.3F, 0.4F, 0.5F, 1.0F};
    const sensor_msgs::Imu imu = ToImuMsg(*ToImuData(wire.packet()), "livox_frame");

    EXPECT_EQ(imu.header.stamp.nsecs, 5'000'000U);
    EXPECT_EQ(imu.header.frame_id, "livox_frame");
    EXPECT_EQ(imu.angular_velocity.x, 0.1F);
    EXPECT_EQ(imu.angular_velocity.z, 0.3F);
    EXPECT_EQ(imu.linear_acceleration.x, 0.4F);
    EXPECT_EQ(imu.linear_acceleration.z, 1.0F);
}

// A stamp after 2106 does not fit a ROS time; the conversion says so instead of wrapping.
TEST(Messages, AStampBeyondTheRosTimeIsAnError)
{
    PointFrame frame;
    frame.base_time = 5'000'000'000'000'000'000;
    frame.points.push_back(PointXyzlt{});
    EXPECT_THROW(ToPointCloud2(frame, "livox_frame"), std::out_of_range);
}

// A packet too short for its sample is no sample.
TEST(Messages, AnImuPacketTooShortForItsSampleIsDropped)
{
    WirePacket wire(kLivoxLidarImuData, 1, kTimestampTypeGptpOrPtp, kBaseNs, sizeof(LivoxLidarImuRawPoint));
    wire.packet().length = 40;
    EXPECT_FALSE(ToImuData(wire.packet()).has_value());
}
