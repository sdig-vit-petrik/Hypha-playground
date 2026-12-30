#include "slung_load/load_shape.h"
#include "slung_load/vehicle.h"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace {

using namespace slung_load;

TEST(LoadShape, ABoxIsAsFarAsItsFacesEdgesAndCorners)
{
  const LoadShape box = LoadShape::box({2.0, 1.0, 0.4});
  EXPECT_NEAR(box.distance({0, 0, 0.5}), 0.3, 1e-12);
  EXPECT_NEAR(box.distance({1.3, 0, 0}), 0.3, 1e-12);
  EXPECT_NEAR(box.distance({1.3, 0.9, 0}), 0.5, 1e-12);
  EXPECT_NEAR(box.distance({1.3, 0.9, 1.4}), std::hypot(0.5, 1.2), 1e-12);
  EXPECT_NEAR(box.distance({0, 0, 0.1}), -0.1, 1e-12);
  EXPECT_NEAR(box.distance({0.95, 0, 0}), -0.05, 1e-12);
}

TEST(LoadShape, TheFacesOfABodyCloseAndHaveItsArea)
{
  for (const LoadShape& shape : {LoadShape::box({2.0, 1.5, 0.4}), LoadShape::load(GRAND_FILE)}) {
    Vec3   sum = Vec3::Zero();
    double up = 0;
    for (const auto& patch : shape.patches()) {
      sum += patch.area * patch.normal;
      up += patch.area * std::max(0.0, patch.normal.z());
      EXPECT_NEAR(shape.distance(patch.at + 0.01 * patch.normal), 0.01, 0.003);
    }
    EXPECT_LT(sum.norm(), 1e-9);  // a wind of the same strength from all around moves nothing
    EXPECT_NEAR(up, shape.legs().empty() ? 3.0 : 2.36, 0.02);
  }
}

TEST(LoadShape, TheGrandHasACurvedSideAndThreeLegsAndItsHooksAreOnIt)
{
  const LoadShape grand = LoadShape::load(GRAND_FILE);
  const Vehicle   vehicle = Vehicle::load(GRAND_FILE);
  const auto      at = [&](double x, double y, double z) { return grand.distance(vehicle.load_lies.conjugate() * Vec3(x, y, z)); };
  EXPECT_LT(at(0.6, 0.7, 0.0), 0.0);
  EXPECT_GT(at(-0.7, 0.7, 0.0), 0.3);  // beside the tail there is nothing
  EXPECT_EQ(grand.legs().size(), 3U);
  EXPECT_NEAR(at(0.546, 0.701, -0.5), -0.04, 1e-9);
  EXPECT_GT(at(0.0, 0.0, -0.5), 0.3);
  for (const Vec3& hook : vehicle.load_hooks) {
    EXPECT_LT(std::abs(grand.distance(hook)), 0.045);
  }
  const Eigen::Vector2d wide = grand.reach(vehicle.load_lies, Vec3::UnitY()), high = grand.reach(vehicle.load_lies, Vec3::UnitZ());
  EXPECT_NEAR(wide[1] - wide[0], 1.5, 0.01);
  EXPECT_NEAR(high[1] - high[0], 0.951, 0.01);
}

TEST(LoadShape, AnOutlineTheWrongWayRoundIsRefused)
{
  EXPECT_THROW(LoadShape({{0, 0}, {0, 1}, {1, 0}}, 0, 1), std::invalid_argument);
  EXPECT_THROW(LoadShape({{0, 0}, {1, 0}, {0, 1}}, 1, 1), std::invalid_argument);
  EXPECT_THROW(LoadShape::load(VEHICLE_FILE), std::exception);
}

}  // namespace
