// The ground: its heights, how a vehicle stands on it, and how the vehicle sees it.

#include "soak_simulator/route.h"
#include "soak_simulator/terrain.h"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace {

using soak_simulator::Attitude;
using soak_simulator::GroundView;
using soak_simulator::Motion;
using soak_simulator::Terrain;

constexpr Terrain::Area kArea{-100.0, 100.0, -60.0, 60.0};

/// Hills of 2 m, and a pavement where x is 20 m or more.
Terrain hills(double kerb = 0.14)
{
    return Terrain({2.0, 100.0, kerb}, kArea, [](double x, double) { return x >= 20.0; });
}

}  // namespace

TEST(Terrain, HillsRiseAndFallAndTheKerbIsOneCellWide)
{
    const Terrain terrain = hills();
    EXPECT_NEAR(terrain.height(0.0, 0.0), 0.0, 1e-3);
    EXPECT_NEAR(terrain.height(-75.0, 0.0), 1.0, 1e-3);   // a quarter of a hill
    EXPECT_NEAR(terrain.height(-75.0, 25.0), 2.0, 1e-3);  // and of the one along y
    EXPECT_NEAR(terrain.height(-25.0, -25.0), -2.0, 1e-3);
    EXPECT_NEAR(terrain.height(20.0, 0.0) - terrain.height(20.0 - Terrain::CELL, 0.0), 0.14, 0.02);
    EXPECT_NEAR(terrain.height(25.0, 0.0), 1.14, 1e-3);
    // beyond the area it is as at its edge
    EXPECT_NEAR(terrain.height(-500.0, 0.0), terrain.height(-100.0, 0.0), 1e-6);
}

TEST(Terrain, AVehicleStandsAsTheHillsAreUnderIt)
{
    const Terrain    terrain = hills(0.0);
    constexpr double kHalf = 1.0;
    for (double heading = -3.0; heading < 3.1; heading += 0.5) {
        for (const auto& [x, y] : {std::pair{3.0, 4.0}, {-40.0, 17.0}, {-61.0, -33.0}}) {
            const Attitude attitude = terrain.attitude(Motion{x, y, heading, 5.0, 0.0, 0.0});
            const double   c = std::cos(heading) * kHalf;
            const double   s = std::sin(heading) * kHalf;
            EXPECT_NEAR(attitude.z, terrain.height(x, y), 1e-3);
            EXPECT_NEAR(-std::tan(attitude.pitch), (terrain.height(x + c, y + s) - terrain.height(x - c, y - s)) / (2.0 * kHalf), 1e-3);
            EXPECT_NEAR(std::tan(attitude.roll) / std::cos(attitude.pitch), (terrain.height(x - s, y + c) - terrain.height(x + s, y - c)) / (2.0 * kHalf), 1e-3);
        }
    }
}

TEST(Terrain, TheVehicleSeesThePlaneItStandsOnAsLevel)
{
    const Terrain    terrain = hills();
    const Motion     ego{15.0, 5.0, 0.7, 5.0, 0.0, 0.0};
    const GroundView view(terrain, ego);
    EXPECT_NEAR(view.height(0.0, 0.0), 0.0, 1e-3);
    EXPECT_NEAR(view.height(2.0, 0.0), 0.0, 0.01);
    EXPECT_NEAR(view.height(0.0, 2.0), 0.0, 0.01);
    // 8 m along x of the map it is on the pavement
    const Terrain    road = hills(0.0);
    const double     x = 8.0 * std::cos(ego.heading);
    const double     y = -8.0 * std::sin(ego.heading);
    EXPECT_NEAR(view.height(x, y) - GroundView(road, ego).height(x, y), 0.14, 1e-3);
}

TEST(Terrain, FlatGroundIsFlatAndWhatMakesNoGroundIsRefused)
{
    const Terrain  flat;
    const Attitude attitude = flat.attitude(Motion{10.0, 20.0, 1.0, 5.0, 0.0, 0.0});
    EXPECT_TRUE(flat.flat());
    EXPECT_EQ(attitude.z, 0.0);
    EXPECT_EQ(attitude.pitch, 0.0);
    EXPECT_EQ(attitude.roll, 0.0);
    EXPECT_TRUE(GroundView(flat, Motion{}).flat());

    const auto nowhere = [](double, double) { return false; };
    EXPECT_THROW(Terrain({-1.0, 100.0, 0.0}, kArea, nowhere), std::invalid_argument);
    EXPECT_THROW(Terrain({1.0, 0.0, 0.0}, kArea, nowhere), std::invalid_argument);
    EXPECT_THROW(Terrain({1.0, 100.0, 0.0}, {0.0, 0.0, 0.0, 10.0}, nowhere), std::invalid_argument);
    EXPECT_THROW(Terrain({1.0, 100.0, 0.0}, {0.0, 1e6, 0.0, 10.0}, nowhere), std::invalid_argument);
}
