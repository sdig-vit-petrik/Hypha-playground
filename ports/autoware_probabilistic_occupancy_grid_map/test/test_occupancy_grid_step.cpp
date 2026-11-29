// The step without a bus: hypha::testing::StepHarness runs PointcloudBasedOccupancyGridMapNode::step() on the clouds and the transforms
// the test delivers. The parameter file is the shipped config/autoware_probabilistic_occupancy_grid_map.toml (a grid of 300 x 300
// cells of 0.5 m, its origin at the vehicle, so the cell of a world point (x, y) is ((x + 75) / 0.5, (y + 75) / 0.5)), and the same
// with the single frame mode on (single_frame_test.toml).

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_probabilistic_occupancy_grid_map/pointcloud_based_occupancy_grid_map_node.h"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace {

using autoware_probabilistic_occupancy_grid_map::PointcloudBasedOccupancyGridMapNode;
using hypha::Time;
using PointCloud2 = PointcloudBasedOccupancyGridMapNode::PointCloud2;
using OccupancyGrid = PointcloudBasedOccupancyGridMapNode::OccupancyGrid;
using Points = std::vector<std::array<float, 3>>;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;
constexpr unsigned int kSide = 300;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

PointCloud2 makeCloud(const Points& points, const std::string& frame, uint32_t secs = 20, uint32_t nsecs = 5)
{
    PointCloud2 cloud;
    cloud.header.frame_id = frame;
    cloud.header.stamp.secs = secs;
    cloud.header.stamp.nsecs = nsecs;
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

geometry_msgs::TransformStamped translation(const std::string& parent, const std::string& child, double x, double y, double z,
                                            uint32_t secs = 0, uint32_t nsecs = 0)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.header.stamp.secs = secs;
    transform.header.stamp.nsecs = nsecs;
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.translation.z = z;
    transform.transform.rotation.w = 1.0;
    return transform;
}

int cell(const OccupancyGrid& grid, double x, double y)
{
    const auto column = static_cast<size_t>((x - grid.info.origin.position.x) / grid.info.resolution);
    const auto row = static_cast<size_t>((y - grid.info.origin.position.y) / grid.info.resolution);
    return grid.data.at(row * grid.info.width + column);
}

struct Rig
{
    explicit Rig(const char* config) : configuration(config), node(), harness(node) {}

    /// The clouds of a step; the transforms come first when the test has delivered them.
    std::vector<OccupancyGrid> step(const std::vector<PointCloud2>& raw, const std::vector<PointCloud2>& obstacle, int64_t at)
    {
        harness.deliver(node.raw_pointcloud, raw, Time::fromNanos(at));
        harness.deliver(node.obstacle_pointcloud, obstacle, Time::fromNanos(at));
        harness.step(node, stepAt(at + 10 * kMilli));
        return harness.sent(node.occupancy_grid_map);
    }

    void vehicleAtTheOriginOfTheMap()
    {
        hypha::testing::deliverStatic(harness, node.transforms, {translation("map", "base_link", 0.0, 0.0, 0.0)});
    }

    hypha::ConfigContext        configuration;
    PointcloudBasedOccupancyGridMapNode node;
    hypha::testing::StepHarness harness;
};

// raw points at 3, 6 and 9 m ahead, the one at 6 m is the obstacle: the scene of the unit test of the core, on a grid of 0.5 m
const Points kRaw{{3.0F, 0.0F, 0.0F}, {6.0F, 0.0F, 0.0F}, {9.0F, 0.0F, 0.0F}};
const Points kObstacle{{6.0F, 0.0F, 0.0F}};

// the cost of upstream's cost_translation_table of the values of the filter after one frame: an obstacle 242, a free cell 51, an unknown cell 128
constexpr int kObstacleAfterOneFrame = 94;
constexpr int kFreeAfterOneFrame = 20;
constexpr int kUnknown = 50;

}  // namespace

TEST(OccupancyGridStep, ThePairOfAStampMakesAGridInTheMapCentredOnTheVehicle)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    const auto sent = rig.step({makeCloud(kRaw, "base_link")}, {makeCloud(kObstacle, "base_link")}, kStart);
    ASSERT_EQ(sent.size(), 1U);
    const OccupancyGrid& grid = sent[0];
    EXPECT_EQ(grid.header.frame_id, "map");
    EXPECT_EQ(grid.header.stamp.secs, 20U);
    EXPECT_EQ(grid.header.stamp.nsecs, 5U);
    EXPECT_EQ(grid.info.width, kSide);
    EXPECT_EQ(grid.info.height, kSide);
    EXPECT_FLOAT_EQ(grid.info.resolution, 0.5F);
    // the grid is 149.5 m long from cell to cell, centred on (0, 0), and aligned to the cells: its origin is at -75 m
    EXPECT_DOUBLE_EQ(grid.info.origin.position.x, -75.0);
    EXPECT_DOUBLE_EQ(grid.info.origin.position.y, -75.0);
    EXPECT_DOUBLE_EQ(grid.info.origin.orientation.w, 1.0);
    ASSERT_EQ(grid.data.size(), static_cast<size_t>(kSide) * kSide);

    EXPECT_EQ(cell(grid, 6.0, 0.0), kObstacleAfterOneFrame);
    EXPECT_EQ(cell(grid, 3.0, 0.0), kFreeAfterOneFrame);
    EXPECT_EQ(cell(grid, 1.0, 0.0), kFreeAfterOneFrame);
    EXPECT_EQ(cell(grid, 9.0, 0.0), kFreeAfterOneFrame);   // the end of the ray of the farthest raw point
    EXPECT_EQ(cell(grid, 8.0, 0.0), kUnknown);             // behind the obstacle, in front of that raw point
    EXPECT_EQ(cell(grid, 12.0, 0.0), kUnknown);
    EXPECT_EQ(cell(grid, 0.0, 20.0), kUnknown);
    EXPECT_EQ(rig.node.gridsPublished(), 1U);
}

TEST(OccupancyGridStep, TheSingleFrameModeSendsTheGridOfTheFrameWithoutTheFilter)
{
    Rig rig(OCCUPANCY_GRID_SINGLE_FRAME_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    const auto sent = rig.step({makeCloud(kRaw, "base_link")}, {makeCloud(kObstacle, "base_link")}, kStart);
    ASSERT_EQ(sent.size(), 1U);
    // the costs of the frame, translated: lethal 255 -> 99 (a probability is not certain), free 0 -> 1, unknown 128 -> 50
    EXPECT_EQ(cell(sent[0], 6.0, 0.0), 99);
    EXPECT_EQ(cell(sent[0], 3.0, 0.0), 1);
    EXPECT_EQ(cell(sent[0], 8.0, 0.0), kUnknown);
}

TEST(OccupancyGridStep, TheRawCloudOfAStepBeforeAndTheObstacleCloudOfTheNextMakeOnePair)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    // upstream's two callbacks: the raw cloud is kept, and the obstacle cloud that has its stamp completes the pair
    EXPECT_TRUE(rig.step({makeCloud(kRaw, "base_link")}, {}, kStart).empty());
    const auto sent = rig.step({}, {makeCloud(kObstacle, "base_link")}, kStart + 100 * kMilli);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(cell(sent[0], 6.0, 0.0), kObstacleAfterOneFrame);
}

TEST(OccupancyGridStep, AnObstacleCloudOfAnotherStampThanTheRawCloudMakesNoGrid)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    EXPECT_TRUE(rig.step({makeCloud(kRaw, "base_link", 20, 5)}, {makeCloud(kObstacle, "base_link", 20, 6)}, kStart).empty());
    // and when the raw cloud of its stamp comes after it, the pair is made
    const auto sent = rig.step({makeCloud(kRaw, "base_link", 20, 6)}, {}, kStart + 100 * kMilli);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].header.stamp.nsecs, 6U);
}

TEST(OccupancyGridStep, TwoPairsOfAStepMakeTwoGridsInTheOrderOfTheirStamps)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    const auto sent = rig.step({makeCloud(kRaw, "base_link", 20, 5), makeCloud(kRaw, "base_link", 20, 6)},
                               {makeCloud(kObstacle, "base_link", 20, 5), makeCloud(kObstacle, "base_link", 20, 6)}, kStart);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent[0].header.stamp.nsecs, 5U);
    EXPECT_EQ(sent[1].header.stamp.nsecs, 6U);
    // the second frame is evidence for the first: the filter has merged them
    EXPECT_EQ(cell(sent[0], 6.0, 0.0), kObstacleAfterOneFrame);
    EXPECT_EQ(cell(sent[1], 6.0, 0.0), 99);
}

TEST(OccupancyGridStep, WithoutTheTransformOfTheVehicleNoGridIsMadeAndTheLaterOneIs)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    EXPECT_TRUE(rig.step({makeCloud(kRaw, "base_link")}, {makeCloud(kObstacle, "base_link")}, kStart).empty());
    EXPECT_EQ(rig.node.pairsDropped(), 1U);
    rig.vehicleAtTheOriginOfTheMap();
    EXPECT_EQ(rig.step({makeCloud(kRaw, "base_link", 20, 7)}, {makeCloud(kObstacle, "base_link", 20, 7)}, kStart + 100 * kMilli).size(), 1U);
    EXPECT_EQ(rig.node.pairsDropped(), 1U);
}

TEST(OccupancyGridStep, CloudsOfASensorFrameAreMovedIntoTheFrameOfTheVehicleBeforeTheHeightFilter)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    // the sensor is 2 m ahead of the vehicle and 0.5 m above it: the points of the scene are 2 m nearer to it, and 0.5 m lower
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {translation("base_link", "lidar", 2.0, 0.0, 0.5)});
    const auto sent = rig.step({makeCloud({{1.0F, 0.0F, -0.5F}, {4.0F, 0.0F, -0.5F}, {7.0F, 0.0F, -0.5F}}, "lidar")},
                               {makeCloud({{4.0F, 0.0F, -0.5F}}, "lidar")}, kStart);
    ASSERT_EQ(sent.size(), 1U);
    // the same grid as of the scene in base_link: the rays start at the scan origin, the vehicle's
    EXPECT_EQ(cell(sent[0], 6.0, 0.0), kObstacleAfterOneFrame);
    EXPECT_EQ(cell(sent[0], 3.0, 0.0), kFreeAfterOneFrame);
    EXPECT_EQ(cell(sent[0], 8.0, 0.0), kUnknown);
}

TEST(OccupancyGridStep, ThePointsAboveTheHeightFilterAreNotInTheGrid)
{
    Rig rig(OCCUPANCY_GRID_SINGLE_FRAME_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    // the limits are -1 and 2 m of base_link: an obstacle at 2.5 m is a bridge
    const auto sent = rig.step({makeCloud(kRaw, "base_link")}, {makeCloud({{6.0F, 0.0F, 2.5F}}, "base_link")}, kStart);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_NE(cell(sent[0], 6.0, 0.0), 99);
    EXPECT_EQ(cell(sent[0], 6.0, 0.0), 1);
}

TEST(OccupancyGridStep, WhatWasSeenStaysWhereItWasWhenTheVehicleMoves)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    // the vehicle drives 5 m in x of the map in a second
    hypha::testing::deliver(rig.harness, rig.node.transforms,
                            {translation("map", "base_link", 0.0, 0.0, 0.0, 20, 0), translation("map", "base_link", 5.0, 0.0, 0.0, 21, 0)});
    const auto first = rig.step({makeCloud(kRaw, "base_link", 20, 5)}, {makeCloud(kObstacle, "base_link", 20, 5)}, kStart);
    ASSERT_EQ(first.size(), 1U);
    EXPECT_EQ(cell(first[0], 6.0, 0.0), kObstacleAfterOneFrame);
    EXPECT_DOUBLE_EQ(first[0].info.origin.position.x, -75.0);

    // 5 m on, the obstacle that was 6 m ahead is 1 m ahead; the grid has moved with the vehicle by whole cells
    const auto second = rig.step({makeCloud({{-2.0F, 0.0F, 0.0F}, {1.0F, 0.0F, 0.0F}, {4.0F, 0.0F, 0.0F}}, "base_link", 21, 0)},
                                 {makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 21, 0)}, kStart + 1000 * kMilli);
    ASSERT_EQ(second.size(), 1U);
    EXPECT_DOUBLE_EQ(second[0].info.origin.position.x, -70.0);
    // the cell of the obstacle in the map, seen twice
    EXPECT_EQ(cell(second[0], 6.0, 0.0), 99);
    // what the first frame knew about a cell that the second did not see is still in it, fading towards unknown (v_ratio, 0.1: the
    // filter forgets what it does not see): the free 51 of 255 is 121 of 255 after a frame without it (the second ray runs from 5 m to 3 m)
    EXPECT_EQ(cell(second[0], 1.0, 0.0), 47);
    // and a cell that both saw free is more free: 51 and then 15 of 255
    EXPECT_EQ(cell(second[0], 9.0, 0.0), 5);
}

TEST(OccupancyGridStep, ACloudThatIsNotXyzFloatPointsIsRefusedAndNoGridIsMade)
{
    Rig rig(OCCUPANCY_GRID_TEST_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    PointCloud2 odd = makeCloud(kRaw, "base_link");
    odd.fields.pop_back();   // no z
    EXPECT_TRUE(rig.step({odd}, {makeCloud(kObstacle, "base_link")}, kStart).empty());
    EXPECT_EQ(rig.node.pairsDropped(), 1U);

    PointCloud2 short_data = makeCloud(kRaw, "base_link", 20, 8);
    short_data.data.resize(short_data.point_step);   // three points, the bytes of one
    EXPECT_TRUE(rig.step({short_data}, {makeCloud(kObstacle, "base_link", 20, 8)}, kStart + 100 * kMilli).empty());
    EXPECT_EQ(rig.node.pairsDropped(), 2U);
}

TEST(OccupancyGridStep, AnEmptyPairMakesAGridOfUnknownCells)
{
    Rig rig(OCCUPANCY_GRID_SINGLE_FRAME_CONFIG);
    rig.vehicleAtTheOriginOfTheMap();
    const auto sent = rig.step({makeCloud({}, "base_link")}, {makeCloud({}, "base_link")}, kStart);
    ASSERT_EQ(sent.size(), 1U);
    for (const int8_t value : sent[0].data) {
        ASSERT_EQ(value, kUnknown);
    }
}
