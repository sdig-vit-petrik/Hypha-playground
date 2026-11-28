// The ray cast and the collision of GridMap against geometry that can be done by hand.

#include "nav2d_sim/grid_map.h"

#include "map_fixture.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace {

using nav2d_sim::GridMap;
using nav2d_sim_test::makeGrid;
using nav2d_sim_test::room;

constexpr double kPi = 3.14159265358979323846;
// the resolution of a map is a float (0.1 m is 0.10000000149 m): a cell edge is exact to ~3e-8
constexpr double kEps = 1e-6;

}  // namespace

TEST(GridMap, ABeamStopsAtTheFaceOfTheWallItHits)
{
    const GridMap map(room(), 65);
    // the wall of the room is the cells 199 (x from 9.9 m) and 0 (up to x = -9.9 m)
    EXPECT_NEAR(map.raycast(0.0, 0.0, 0.0, 20.0).value(), 9.9, kEps);
    EXPECT_NEAR(map.raycast(0.0, 0.0, kPi, 20.0).value(), 9.9, kEps);
    EXPECT_NEAR(map.raycast(0.0, 0.0, kPi / 2.0, 20.0).value(), 9.9, kEps);
    EXPECT_NEAR(map.raycast(0.0, 0.0, -kPi / 2.0, 20.0).value(), 9.9, kEps);
    // from another place along x
    EXPECT_NEAR(map.raycast(4.0, 1.0, 0.0, 20.0).value(), 5.9, kEps);
}

TEST(GridMap, AnObliqueBeamTravelsTheHypotenuse)
{
    const GridMap map(room(), 65);
    const double  angle = kPi / 6.0;  // 30 degrees: the east wall is hit before the north one
    EXPECT_NEAR(map.raycast(0.0, 0.0, angle, 20.0).value(), 9.9 / std::cos(angle), kEps);
    // 45 degrees at the corner: both faces at once
    EXPECT_NEAR(map.raycast(0.0, 0.0, kPi / 4.0, 20.0).value(), 9.9 * std::sqrt(2.0), kEps);
    // a beam that grazes along the wall hits the far end of the room, not the side
    EXPECT_NEAR(map.raycast(0.0, 9.85, 0.0, 20.0).value(), 9.9, kEps);
}

TEST(GridMap, ABeamPastItsMaximumRangeHitsNothing)
{
    const GridMap map(room(), 65);
    EXPECT_FALSE(map.raycast(0.0, 0.0, 0.0, 9.8).has_value());
    EXPECT_TRUE(map.raycast(0.0, 0.0, 0.0, 9.95).has_value());
}

TEST(GridMap, ABeamThatStartsInsideAWallIsAtZero)
{
    const GridMap map(room(), 65);
    EXPECT_DOUBLE_EQ(map.raycast(9.95, 0.0, 0.0, 5.0).value(), 0.0);
}

TEST(GridMap, ABeamThatStartsOutsideTheMapSeesNothing)
{
    const GridMap map(room(), 65);
    EXPECT_FALSE(map.raycast(15.0, 0.0, kPi, 50.0).has_value());
    EXPECT_FALSE(map.raycast(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 5.0).has_value());
}

TEST(GridMap, ABeamThatLeavesAnOpenMapSeesNothingBeyondIt)
{
    // no wall: free all round, 10 m square
    const GridMap map(makeGrid(100, 100, 0.1, 0.0, 0.0, 0.0, [](uint32_t, uint32_t) -> int8_t { return 0; }), 65);
    EXPECT_FALSE(map.raycast(5.0, 5.0, 0.0, 50.0).has_value());
}

TEST(GridMap, FreeAndUnknownCellsAreSeenThrough)
{
    // -1 (unknown) and 50 (below the threshold) are open; 65 is a wall
    const GridMap map(
        makeGrid(100, 10, 0.1, 0.0, 0.0, 0.0, [](uint32_t ix, uint32_t) -> int8_t {
            if (ix == 30) return -1;
            if (ix == 40) return 50;
            if (ix == 60) return 65;
            return 0;
        }),
        65);
    EXPECT_NEAR(map.raycast(0.05, 0.5, 0.0, 20.0).value(), 6.0 - 0.05, kEps);
    // a lower threshold turns the 50 into a wall
    const GridMap strict(
        makeGrid(100, 10, 0.1, 0.0, 0.0, 0.0, [](uint32_t ix, uint32_t) -> int8_t { return ix == 40 ? 50 : 0; }), 50);
    EXPECT_NEAR(strict.raycast(0.05, 0.5, 0.0, 20.0).value(), 4.0 - 0.05, kEps);
}

TEST(GridMap, TheOriginOfTheMapPlacesItsCells)
{
    // a wall at cell column 20 of a map whose origin is at x = 3: the face is at x = 3 + 2.0
    const GridMap map(
        makeGrid(50, 10, 0.1, 3.0, -0.5, 0.0, [](uint32_t ix, uint32_t) -> int8_t { return ix == 20 ? 100 : 0; }), 65);
    EXPECT_NEAR(map.raycast(3.5, 0.0, 0.0, 20.0).value(), 5.0 - 3.5, kEps);
    // from the other side
    EXPECT_NEAR(map.raycast(7.0, 0.0, kPi, 20.0).value(), 7.0 - 5.1, kEps);
}

TEST(GridMap, TheYawOfTheOriginTurnsTheMap)
{
    // the same wall (column 20, one cell thick) in a map turned by 90 degrees about (0, 0): the
    // wall is the line y = 2.0 .. 2.1 of the map frame, for x from 0 to -1 (rows run along -x)
    const GridMap map(
        makeGrid(50, 10, 0.1, 0.0, 0.0, kPi / 2.0, [](uint32_t ix, uint32_t) -> int8_t { return ix == 20 ? 100 : 0; }), 65);
    // grid x is map y, grid y is map -x: the cell (20, j) is at y in [2, 2.1], x in [-(j+1)/10, -j/10]
    EXPECT_NEAR(map.raycast(-0.5, 0.5, kPi / 2.0, 20.0).value(), 2.0 - 0.5, kEps);
    // the beam straight along map x never meets it: it is inside the map's rows, it leaves
    EXPECT_FALSE(map.raycast(-0.5, 0.5, kPi, 20.0).has_value());
}

TEST(GridMap, TheRobotsDiskTouchesTheNearestCellNotTheCenterOne)
{
    const GridMap map(room(), 65);
    // 9.8 m from the center the disk of 0.1 m reaches the face of the wall at 9.9 m, no more
    EXPECT_FALSE(map.collides(9.79, 0.0, 0.1));
    EXPECT_TRUE(map.collides(9.81, 0.0, 0.1));
    // the corner of a cell: the disk reaches it by the diagonal, not the side
    const GridMap block(
        makeGrid(20, 20, 1.0, 0.0, 0.0, 0.0, [](uint32_t ix, uint32_t iy) -> int8_t { return (ix == 10 && iy == 10) ? 100 : 0; }), 65);
    EXPECT_FALSE(block.collides(9.0, 9.0, 1.0));      // distance to the corner (10, 10): sqrt(2) > 1
    EXPECT_TRUE(block.collides(9.3, 9.3, 1.0));       // 0.99 < 1
    EXPECT_TRUE(block.collides(10.5, 10.5, 0.1));     // inside the cell
}

TEST(GridMap, TheEdgeOfTheMapIsAWallToTheRobot)
{
    const GridMap open(makeGrid(100, 100, 0.1, 0.0, 0.0, 0.0, [](uint32_t, uint32_t) -> int8_t { return 0; }), 65);
    EXPECT_FALSE(open.collides(5.0, 5.0, 0.2));
    EXPECT_TRUE(open.collides(0.1, 5.0, 0.2));    // the disk is partly outside
    EXPECT_TRUE(open.collides(50.0, 5.0, 0.2));   // all outside
    EXPECT_TRUE(open.collides(std::numeric_limits<double>::quiet_NaN(), 5.0, 0.2));
}

TEST(GridMap, AMapThatIsNoMapIsRefused)
{
    auto grid = room();
    grid.data.pop_back();
    EXPECT_THROW(GridMap(grid, 65), std::invalid_argument);   // data does not fit width x height
    grid = room();
    grid.info.resolution = 0.0F;
    EXPECT_THROW(GridMap(grid, 65), std::invalid_argument);
    grid.info.resolution = std::numeric_limits<float>::quiet_NaN();
    EXPECT_THROW(GridMap(grid, 65), std::invalid_argument);
    EXPECT_THROW(GridMap(room(), 0), std::invalid_argument);
    EXPECT_THROW(GridMap(room(), 101), std::invalid_argument);
}
