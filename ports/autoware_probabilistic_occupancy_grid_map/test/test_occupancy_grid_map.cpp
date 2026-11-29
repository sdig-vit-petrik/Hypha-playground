// The grid map of one frame (the fixed blind spot) and the filter that merges the frames, on grids small enough to work out by hand:
// 20 x 20 cells of 1 m, the grid map origin at (-10, -10), so the cell of a world point (x, y) is (x + 10, y + 10).
// What the kernels of upstream do on the GPU is what these expect: the rays of the raw cloud are free, the obstacle is lethal, the cells
// behind an obstacle up to the next raw point are unknown.

#include "autoware/probabilistic_occupancy_grid_map/cost_value/cost_value.hpp"
#include "autoware/probabilistic_occupancy_grid_map/costmap_2d/occupancy_grid_map_fixed.hpp"
#include "autoware/probabilistic_occupancy_grid_map/updater/binary_bayes_filter_updater.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace {


using autoware::occupancy_grid_map::costmap_2d::OccupancyGridMapBBFUpdater;
using autoware::occupancy_grid_map::costmap_2d::OccupancyGridMapFixedBlindSpot;
using autoware::occupancy_grid_map::cost_value::FREE_SPACE;
using autoware::occupancy_grid_map::cost_value::LETHAL_OBSTACLE;
using autoware::occupancy_grid_map::cost_value::NO_INFORMATION;
using Points = std::vector<std::array<float, 3>>;

constexpr unsigned int kCells = 20;

/// The parameter files of upstream, as the core declares them.
rclcpp::node_interfaces::NodeParametersInterface parameters(double distance_margin = 1.0)
{
    const std::map<std::string, double> values{
        {"OccupancyGridMapFixedBlindSpot.distance_margin", distance_margin},
        {"probability_matrix.occupied_to_occupied", 0.95},
        {"probability_matrix.occupied_to_free", 0.05},
        {"probability_matrix.free_to_free", 0.8},
        {"probability_matrix.free_to_occupied", 0.2},
        {"v_ratio", 0.1},
    };
    return rclcpp::node_interfaces::NodeParametersInterface(
        [values](const std::string& name, rclcpp::ParameterType) { return rclcpp::ParameterValue(values.at(name)); });
}

/// A cloud of x, y, z and one more float (a point of 16 bytes: the step is the step of the points, not of three floats).
HostPointCloud2 cloud(const Points& points)
{
    HostPointCloud2 result;
    result.width = static_cast<uint32_t>(points.size());
    result.height = 1;
    result.point_step = 16;
    result.data.resize(points.size() * 16);
    for (size_t i = 0; i < points.size(); ++i) {
        const float point[4] = {points[i][0], points[i][1], points[i][2], 1.0F};
        std::memcpy(result.data.data() + i * 16, point, sizeof(point));
    }
    return result;
}

geometry_msgs::msg::Pose pose(double x, double y, double yaw)
{
    geometry_msgs::msg::Pose result;
    result.position.x = x;
    result.position.y = y;
    result.orientation.z = std::sin(yaw / 2);
    result.orientation.w = std::cos(yaw / 2);
    return result;
}

struct Frame
{
    explicit Frame(double distance_margin = 1.0) : map(kCells, kCells, 1.0F)
    {
        auto source = parameters(distance_margin);
        map.initRosParam(source);
        map.setHeightLimit(-std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity());
        map.resetMaps();
        map.updateOrigin(-10.0, -10.0);
    }

    void update(const Points& raw, const Points& obstacle, const geometry_msgs::msg::Pose& robot = pose(0, 0, 0),
                const geometry_msgs::msg::Pose& scan_origin = pose(0, 0, 0))
    {
        map.updateWithPointCloud(cloud(raw), cloud(obstacle), robot, scan_origin);
    }

    int at(unsigned int x, unsigned int y) const { return map.getCost(x, y); }

    OccupancyGridMapFixedBlindSpot map;
};

}  // namespace

TEST(OccupancyGridMapFixed, ARayOfTheRawCloudIsFreeTheObstacleIsLethalAndTheCellsBehindItUpToTheNextRawPointAreUnknown)
{
    Frame frame;
    // raw points at 3, 6 and 9 m along +x; the one at 6 m is the obstacle
    frame.update({{3, 0, 0}, {6, 0, 0}, {9, 0, 0}}, {{6, 0, 0}});
    for (unsigned int x = 10; x <= 15; ++x) {
        EXPECT_EQ(frame.at(x, 10), FREE_SPACE) << "x=" << x;
    }
    EXPECT_EQ(frame.at(16, 10), LETHAL_OBSTACLE);
    EXPECT_EQ(frame.at(17, 10), NO_INFORMATION);
    EXPECT_EQ(frame.at(18, 10), NO_INFORMATION);
    // the ray ends at the raw point, which is free: the obstacle is in front of it, not at it
    EXPECT_EQ(frame.at(19, 10), FREE_SPACE);
    // everything that no ray crossed is unknown
    int known = 0;
    for (unsigned int y = 0; y < kCells; ++y) {
        for (unsigned int x = 0; x < kCells; ++x) {
            known += frame.at(x, y) != NO_INFORMATION ? 1 : 0;
        }
    }
    EXPECT_EQ(known, 6 + 1 + 1);
}

TEST(OccupancyGridMapFixed, AnObstacleWithNoRawPointBehindItLeavesTheRestUnknown)
{
    Frame frame;
    frame.update({{3, 0, 0}, {6, 0, 0}}, {{6, 0, 0}});
    for (unsigned int x = 10; x <= 15; ++x) {
        EXPECT_EQ(frame.at(x, 10), FREE_SPACE);
    }
    EXPECT_EQ(frame.at(16, 10), LETHAL_OBSTACLE);
    for (unsigned int x = 17; x < kCells; ++x) {
        EXPECT_EQ(frame.at(x, 10), NO_INFORMATION) << "x=" << x;
    }
}

TEST(OccupancyGridMapFixed, TwoObstaclesFartherApartThanTheMarginAreLinkedByUnknownCells)
{
    Frame frame;
    // obstacles at 4 m and 8 m of one ray, and nothing of the raw cloud between them but the obstacles themselves
    frame.update({{4, 0, 0}, {8, 0, 0}}, {{4, 0, 0}, {8, 0, 0}});
    EXPECT_EQ(frame.at(14, 10), LETHAL_OBSTACLE);
    EXPECT_EQ(frame.at(18, 10), LETHAL_OBSTACLE);
    for (unsigned int x = 15; x <= 17; ++x) {
        EXPECT_EQ(frame.at(x, 10), NO_INFORMATION) << "x=" << x;
    }
    for (unsigned int x = 10; x <= 13; ++x) {
        EXPECT_EQ(frame.at(x, 10), FREE_SPACE) << "x=" << x;
    }
}

TEST(OccupancyGridMapFixed, TwoObstaclesWithNoRawPointBetweenOrBehindThemAreLinkedByUnknownCellsToo)
{
    Frame frame;
    // the rays reach the first obstacle only: nothing of the raw cloud shows what is behind it, up to the second obstacle
    frame.update({{4, 0, 0}}, {{4, 0, 0}, {8, 0, 0}});
    for (unsigned int x = 10; x <= 13; ++x) {
        EXPECT_EQ(frame.at(x, 10), FREE_SPACE) << "x=" << x;
    }
    EXPECT_EQ(frame.at(14, 10), LETHAL_OBSTACLE);
    for (unsigned int x = 15; x <= 17; ++x) {
        EXPECT_EQ(frame.at(x, 10), NO_INFORMATION) << "x=" << x;
    }
    EXPECT_EQ(frame.at(18, 10), LETHAL_OBSTACLE);
}

TEST(OccupancyGridMapFixed, ARawPointBetweenTwoObstaclesNearerToTheFirstIsTheEndOfItsUnknownCellsAndIsFree)
{
    Frame frame;
    // obstacles at 3 m and 9 m, a raw point between them at 6 m: it is 3 m from the first obstacle and 3 m from the second, nearer than the 6 m
    // between the obstacles: the cells from the first obstacle up to the raw point are unknown, and the raw point is free
    frame.update({{6, 0, 0}}, {{3, 0, 0}, {9, 0, 0}});
    for (unsigned int x = 10; x <= 12; ++x) {
        EXPECT_EQ(frame.at(x, 10), FREE_SPACE) << "x=" << x;
    }
    EXPECT_EQ(frame.at(13, 10), LETHAL_OBSTACLE);
    EXPECT_EQ(frame.at(14, 10), NO_INFORMATION);
    EXPECT_EQ(frame.at(15, 10), NO_INFORMATION);
    EXPECT_EQ(frame.at(16, 10), FREE_SPACE);
    EXPECT_EQ(frame.at(17, 10), NO_INFORMATION);
    EXPECT_EQ(frame.at(18, 10), NO_INFORMATION);
    EXPECT_EQ(frame.at(19, 10), LETHAL_OBSTACLE);
}

TEST(OccupancyGridMapFixed, TheCloudsAreInTheFrameOfTheRobotAndTheGridIsInTheMap)
{
    Frame frame;
    // the robot stands at (2, 0) of the map, turned by 90 degrees: the point 3 m ahead of it is at (2, 3), the scan origin is the robot
    const auto robot = pose(2.0, 0.0, M_PI / 2);
    frame.update({{3, 0, 0}}, {{3, 0, 0}}, robot, robot);
    EXPECT_EQ(frame.at(12, 13), LETHAL_OBSTACLE);
    for (unsigned int y = 10; y < 13; ++y) {
        EXPECT_EQ(frame.at(12, y), FREE_SPACE) << "y=" << y;
    }
    // and the ray did not go the other way
    EXPECT_EQ(frame.at(15, 10), NO_INFORMATION);
}

TEST(OccupancyGridMapFixed, TheScanOriginIsWhereTheRaysStart)
{
    Frame frame;
    // the points are in the frame of the robot (the map's origin), the rays are those of a sensor 4 m ahead of it
    frame.update({{8, 0, 0}}, {}, pose(0, 0, 0), pose(4.0, 0.0, 0.0));
    for (unsigned int x = 14; x <= 18; ++x) {
        EXPECT_EQ(frame.at(x, 10), FREE_SPACE) << "x=" << x;
    }
    EXPECT_EQ(frame.at(13, 10), NO_INFORMATION);
}

TEST(OccupancyGridMapFixed, PointsOutsideTheHeightLimitsAreIgnored)
{
    Frame frame;
    frame.map.setHeightLimit(-1.0, 2.0);
    frame.update({{3, 0, 0.5F}, {6, 0, 3.0F}}, {{5, 0, 0.0F}, {7, 0, -2.0F}});
    EXPECT_EQ(frame.at(13, 10), FREE_SPACE);   // the end of the ray of the raw point at 3 m
    EXPECT_EQ(frame.at(15, 10), LETHAL_OBSTACLE);
    EXPECT_EQ(frame.at(16, 10), NO_INFORMATION);   // the raw point at 6 m is too high: nothing is traced to it
    EXPECT_EQ(frame.at(17, 10), NO_INFORMATION);   // and the obstacle at 7 m too low
}

TEST(OccupancyGridMapFixed, APointThatIsNotFiniteOrIsFarOutsideTheMapChangesNothing)
{
    Frame frame;
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    frame.update({{inf, 0, 0}, {0, nan, 0}, {1.0e30F, 0, 0}, {0, 1.0e30F, 0}, {-1.0e30F, 0, 0}}, {{inf, 0, 0}, {1.0e30F, 1.0e30F, 0}});
    for (unsigned int y = 0; y < kCells; ++y) {
        for (unsigned int x = 0; x < kCells; ++x) {
            EXPECT_EQ(frame.at(x, y), NO_INFORMATION) << "(" << x << ", " << y << ")";
        }
    }
}

TEST(OccupancyGridMapFixed, AFrameStartsFromUnknownEveryTime)
{
    Frame frame;
    frame.update({{3, 0, 0}}, {});
    EXPECT_EQ(frame.at(12, 10), FREE_SPACE);
    frame.update({}, {});
    EXPECT_EQ(frame.at(12, 10), NO_INFORMATION);
}

namespace {

struct Updater
{
    Updater() : updater(kCells, kCells, 1.0F)
    {
        auto source = parameters();
        updater.initRosParam(source);
        updater.updateOrigin(-10.0, -10.0);
    }
    OccupancyGridMapBBFUpdater updater;
};

}  // namespace

TEST(OccupancyGridMapBBFUpdater, ALethalCellBecomesLikelyOccupiedAFreeOneLikelyFreeAndAnUnknownOneStaysUnknown)
{
    Frame frame;
    frame.map.getCharMap()[frame.map.getIndex(0, 0)] = LETHAL_OBSTACLE;
    frame.map.getCharMap()[frame.map.getIndex(1, 0)] = FREE_SPACE;
    frame.map.getCharMap()[frame.map.getIndex(2, 0)] = NO_INFORMATION;

    Updater state;
    ASSERT_TRUE(state.updater.update(frame.map));
    // from the unknown 128/255 = 0.502 with P(occupied | lethal) = 0.95 and P(lethal | free) = 0.05: 0.950 -> 242;
    // with P(free | free) = 0.8 and P(free | occupied) = 0.2: 0.201 -> 51; the unknown one stays at 0.500 -> 128
    EXPECT_EQ(state.updater.getCost(0, 0), 242);
    EXPECT_EQ(state.updater.getCost(1, 0), 51);
    EXPECT_EQ(state.updater.getCost(2, 0), 128);

    // the same observation again is more evidence: 0.949 -> 0.997 (254, the upper limit of a probability that is not certain), 0.2 -> 0.059 (15)
    ASSERT_TRUE(state.updater.update(frame.map));
    EXPECT_EQ(state.updater.getCost(0, 0), 254);
    EXPECT_EQ(state.updater.getCost(1, 0), 15);
}

TEST(OccupancyGridMapBBFUpdater, TheCellsAreKeptInTheWorldWhenTheOriginMoves)
{
    Frame frame;
    frame.map.getCharMap()[frame.map.getIndex(5, 3)] = LETHAL_OBSTACLE;
    Updater state;
    ASSERT_TRUE(state.updater.update(frame.map));
    ASSERT_EQ(state.updater.getCost(5, 3), 242);

    // the grid moves by two cells in x and one in -y: what was seen at (5, 3) is now at (3, 4), and the cells that came in are unknown
    state.updater.updateOrigin(-8.0, -11.0);
    EXPECT_EQ(state.updater.getCost(3, 4), 242);
    EXPECT_EQ(state.updater.getCost(5, 3), 128);
    EXPECT_EQ(state.updater.getOriginX(), -8.0);
    EXPECT_EQ(state.updater.getOriginY(), -11.0);
    // a move by more than the grid forgets everything
    state.updater.updateOrigin(100.0, 100.0);
    for (unsigned int y = 0; y < kCells; ++y) {
        for (unsigned int x = 0; x < kCells; ++x) {
            EXPECT_EQ(state.updater.getCost(x, y), 128);
        }
    }
}
