// The step without a bus: hypha::testing::StepHarness runs CropBoxFilterNode::step() on the clouds and the transforms the
// test delivers. The parameter files are this test's (crop_box_test.toml, crop_box_frames_test.toml).

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_crop_box_filter/crop_box_filter_node.h"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace {

using autoware_crop_box_filter::CropBoxFilterNode;
using hypha::Time;
using PointCloud2 = CropBoxFilterNode::PointCloud2;
using Points = std::vector<std::array<float, 3>>;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

PointCloud2 makeCloud(const Points& points, const std::string& frame)
{
    PointCloud2 cloud;
    cloud.header.frame_id = frame;
    cloud.header.stamp.secs = 20;
    cloud.header.stamp.nsecs = 5;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const auto& point : points) {
        *x = point[0];
        *y = point[1];
        *z = point[2];
        ++x;
        ++y;
        ++z;
    }
    return cloud;
}

Points pointsOf(const PointCloud2& cloud)
{
    Points points;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
        points.push_back({*x, *y, *z});
    }
    return points;
}

geometry_msgs::TransformStamped translation(const std::string& parent, const std::string& child, double x, double y, double z)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.translation.z = z;
    transform.transform.rotation.w = 1.0;
    return transform;
}

struct Rig
{
    explicit Rig(const char* config)
    : configuration(config), node(), harness(node)
    {
    }

    std::vector<PointCloud2> send(const PointCloud2& cloud, int64_t at)
    {
        harness.deliver(node.input, std::vector<PointCloud2>{cloud}, Time::fromNanos(at));
        harness.step(node, stepAt(at + 10 * kMilli));
        return harness.sent(node.output);
    }

    hypha::ConfigContext         configuration;
    CropBoxFilterNode            node;
    hypha::testing::StepHarness  harness;
};

}  // namespace

TEST(CropBoxStep, ThePointsInsideTheBoxAreKeptAndTheOthersDropped)
{
    Rig rig(CROP_BOX_TEST_CONFIG);
    const auto sent = rig.send(makeCloud({{0.0F, 0.0F, 0.0F}, {0.5F, -0.5F, 0.9F}, {2.0F, 0.0F, 0.0F}, {0.0F, 0.0F, -3.0F}}, "base_link"), kStart);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(pointsOf(sent[0]), (Points{{0.0F, 0.0F, 0.0F}, {0.5F, -0.5F, 0.9F}}));
    EXPECT_EQ(sent[0].header.frame_id, "base_link");
    EXPECT_EQ(sent[0].header.stamp.secs, 20U);
    EXPECT_EQ(sent[0].header.stamp.nsecs, 5U);
    EXPECT_EQ(sent[0].width, 2U);
}

TEST(CropBoxStep, NegativeKeepsThePointsOutsideTheBox)
{
    Rig rig(CROP_BOX_NEGATIVE_CONFIG);
    EXPECT_TRUE(rig.node.config().keep_outside_box);
    const auto sent = rig.send(makeCloud({{0.0F, 0.0F, 0.0F}, {2.0F, 0.0F, 0.0F}}, "base_link"), kStart);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(pointsOf(sent[0]), (Points{{2.0F, 0.0F, 0.0F}}));
}

TEST(CropBoxStep, APointWithNanIsIgnored)
{
    Rig rig(CROP_BOX_TEST_CONFIG);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const auto sent = rig.send(makeCloud({{nan, 0.0F, 0.0F}, {0.1F, 0.1F, 0.1F}}, "base_link"), kStart);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(pointsOf(sent[0]), (Points{{0.1F, 0.1F, 0.1F}}));
}

TEST(CropBoxStep, ACloudWithNoZFieldIsRefusedAndNothingIsSent)
{
    Rig rig(CROP_BOX_TEST_CONFIG);
    PointCloud2 cloud = makeCloud({{0.0F, 0.0F, 0.0F}}, "base_link");
    cloud.fields.pop_back();   // no z
    EXPECT_TRUE(rig.send(cloud, kStart).empty());
}

TEST(CropBoxStep, ACloudWhoseDataIsShorterThanItsSizeIsRefused)
{
    Rig rig(CROP_BOX_TEST_CONFIG);
    PointCloud2 cloud = makeCloud({{0.0F, 0.0F, 0.0F}, {0.1F, 0.0F, 0.0F}}, "base_link");
    cloud.data.resize(cloud.point_step);
    EXPECT_TRUE(rig.send(cloud, kStart).empty());
}

TEST(CropBoxStep, TheBoxIsSentAsAPolygonInTheFrameOfTheBox)
{
    Rig rig(CROP_BOX_TEST_CONFIG);
    rig.send(makeCloud({{0.0F, 0.0F, 0.0F}}, "base_link"), kStart);
    const auto polygons = rig.harness.sent(rig.node.crop_box_polygon);
    ASSERT_EQ(polygons.size(), 1U);
    EXPECT_EQ(polygons[0].header.frame_id, "base_link");
    EXPECT_EQ(polygons[0].polygon.points.size(), 16U);
}

TEST(CropBoxStep, WithoutTheTransformsACloudIsNotCroppedAndWithThemItIsMovedIntoTheBoxAndOut)
{
    Rig rig(CROP_BOX_FRAMES_CONFIG);
    EXPECT_FALSE(rig.node.transformsReady());
    // a point 4.5 m behind the sensor: the sensor is at (5, 0, 0) of base_link, so it is (0.5, 0, 0) there, inside
    const PointCloud2 cloud = makeCloud({{-4.5F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F}}, "sensor");
    EXPECT_TRUE(rig.send(cloud, kStart).empty());
    EXPECT_FALSE(rig.node.transformsReady());

    // base_link is at (10, 0, 0) of map
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {translation("base_link", "sensor", 5.0, 0.0, 0.0), translation("map", "base_link", 10.0, 0.0, 0.0)});
    const auto sent = rig.send(cloud, kStart + 100 * kMilli);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_TRUE(rig.node.transformsReady());
    // the second point is at (5, 0, 0) of base_link: outside; the first is at (0.5, 0, 0), and (10.5, 0, 0) of map
    EXPECT_EQ(pointsOf(sent[0]), (Points{{10.5F, 0.0F, 0.0F}}));
    EXPECT_EQ(sent[0].header.frame_id, "map");
}

TEST(CropBoxStep, TheLoanSendsTheBytesOfTheCoresMessage)
{
    Rig rig(CROP_BOX_FRAMES_CONFIG);
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {translation("base_link", "sensor", 5.0, 0.0, 0.0), translation("map", "base_link", 10.0, 0.0, 0.0)});
    const PointCloud2 cloud = makeCloud({{-4.5F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F}, {-4.9F, 0.2F, -0.1F}}, "sensor");
    const auto sent = rig.send(cloud, kStart);
    ASSERT_EQ(sent.size(), 1U);
    // the message path of the core, with the transforms the step found
    const PointCloud2 expected = autoware::crop_box_filter::CropBoxFilter(rig.node.config()).filter(cloud).pointcloud;
    EXPECT_EQ(sent[0].data, expected.data);
    EXPECT_EQ(sent[0].width, expected.width);
    EXPECT_EQ(sent[0].row_step, expected.row_step);
    EXPECT_EQ(sent[0].point_step, expected.point_step);
    EXPECT_EQ(sent[0].fields.size(), expected.fields.size());
    EXPECT_EQ(sent[0].header.frame_id, expected.header.frame_id);
    EXPECT_EQ(sent[0].width, 2U);
}
