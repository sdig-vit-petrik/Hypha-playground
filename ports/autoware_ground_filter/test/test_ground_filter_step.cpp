// The step without a bus: hypha::testing::StepHarness runs GroundFilterNode::step() on the clouds the test delivers.
// The parameter file is the shipped config/autoware_ground_filter.toml (the input on its topic).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware_ground_filter/ground_filter_node.h"
#include <autoware_pcl_conversions/hypha_pcl_conversions.hpp>

#include <autoware/point_types/types.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <vector>

namespace {

using autoware_ground_filter::GroundFilterNode;
using hypha::Time;
using PointCloud2 = GroundFilterNode::PointCloud2;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

/// A flat ground (z = 0) of 100 points around the vehicle and, above it, 25 points of an obstacle (z from 0.6 to 1.4).
PointCloud2 makeScene()
{
    pcl::PointCloud<autoware::point_types::PointXYZIRC> cloud;
    for (int i = 0; i < 100; ++i) {
        autoware::point_types::PointXYZIRC point;
        point.x = static_cast<float>(i % 10) * 1.5F - 6.0F;
        point.y = static_cast<float>(i / 10) * 1.5F - 6.0F;
        point.z = 0.0F;
        point.intensity = 100;
        point.return_type = 1;
        point.channel = 0;
        cloud.push_back(point);
    }
    for (int i = 0; i < 25; ++i) {
        autoware::point_types::PointXYZIRC point;
        point.x = 8.0F + static_cast<float>(i % 5) * 0.1F;
        point.y = static_cast<float>(i / 5) * 0.1F;
        point.z = 0.6F + static_cast<float>(i) * 0.033F;
        point.intensity = 100;
        point.return_type = 1;
        point.channel = 0;
        cloud.push_back(point);
    }
    PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = "base_link";
    message.header.stamp.secs = 20;
    message.header.stamp.nsecs = 7;
    return message;
}

struct Rig
{
    Rig() : configuration(GROUND_FILTER_TEST_CONFIG), node(), harness(node) {}

    std::vector<PointCloud2> send(const PointCloud2& cloud)
    {
        harness.deliver(node.input, std::vector<PointCloud2>{cloud}, Time::fromNanos(kStart));
        harness.step(node, stepAt(kStart + 10 * kMilli));
        return harness.sent(node.output);
    }

    hypha::ConfigContext        configuration;
    GroundFilterNode            node;
    hypha::testing::StepHarness harness;
};

}  // namespace

TEST(GroundFilterStep, TheParametersAreTheOnesOfTheFile)
{
    Rig rig;
    const auto& p = rig.node.parameters();
    EXPECT_TRUE(p.elevation_grid_mode);
    EXPECT_NEAR(p.global_slope_max_angle_rad, 10.0F * 3.14159265F / 180.0F, 1e-6);
    EXPECT_NEAR(p.radial_divider_angle_rad, 1.0F * 3.14159265F / 180.0F, 1e-6);
    EXPECT_FLOAT_EQ(p.wheel_base_m, 2.74F);
    EXPECT_FLOAT_EQ(p.vehicle_height_m, 2.5F);
    EXPECT_FLOAT_EQ(p.grid_size_m, 0.5F);
    EXPECT_EQ(p.ground_grid_buffer_size, 4);
}

TEST(GroundFilterStep, TheGroundIsDroppedAndTheObstacleKeptWithTheHeaderOfTheInput)
{
    Rig         rig;
    const auto  sent = rig.send(makeScene());
    ASSERT_EQ(sent.size(), 1U);
    const PointCloud2& out = sent[0];
    EXPECT_EQ(out.header.frame_id, "base_link");
    EXPECT_EQ(out.header.stamp.secs, 20U);
    EXPECT_EQ(out.header.stamp.nsecs, 7U);
    EXPECT_EQ(out.point_step, makeScene().point_step);

    pcl::PointCloud<autoware::point_types::PointXYZIRC> kept;
    pcl::fromROSMsg(out, kept);
    ASSERT_GT(kept.size(), 0U);
    EXPECT_LT(kept.size(), 125U);
    // every point kept is above the ground, and the obstacle is all there
    size_t obstacle = 0;
    for (const auto& point : kept.points) {
        EXPECT_GT(point.z, 0.3F) << "(" << point.x << ", " << point.y << ")";
        obstacle += point.x > 7.5F ? 1 : 0;
    }
    EXPECT_EQ(obstacle, 25U);
}

TEST(GroundFilterStep, ACloudOfAnotherLayoutIsRefusedAndNothingIsSent)
{
    Rig rig;
    PointCloud2 cloud = makeScene();
    cloud.fields.pop_back();   // no channel: PointXYZIR, not PointXYZIRC
    EXPECT_TRUE(rig.send(cloud).empty());
}

TEST(GroundFilterStep, AnEmptyCloudIsRefusedAndNothingIsSent)
{
    Rig rig;
    PointCloud2 cloud = makeScene();
    cloud.width = 0;
    cloud.row_step = 0;
    cloud.data.clear();
    EXPECT_TRUE(rig.send(cloud).empty());
}

TEST(GroundFilterStep, TheLoanSendsTheBytesOfTheCoresMessage)
{
    Rig        rig;
    const auto scene = std::make_shared<const PointCloud2>(makeScene());
    const auto sent = rig.send(*scene);
    ASSERT_EQ(sent.size(), 1U);
    // the message path of the core, with the node's parameters
    autoware::ground_filter::GroundFilter core(rig.node.parameters());
    const auto expected = core.filter(scene);
    ASSERT_TRUE(expected.has_value()) << expected.error();
    EXPECT_EQ(sent[0].data, expected->data);
    EXPECT_EQ(sent[0].width, expected->width);
    EXPECT_EQ(sent[0].row_step, expected->row_step);
    EXPECT_EQ(sent[0].point_step, expected->point_step);
    EXPECT_EQ(sent[0].fields.size(), expected->fields.size());
    EXPECT_EQ(sent[0].header.frame_id, expected->header.frame_id);
}
