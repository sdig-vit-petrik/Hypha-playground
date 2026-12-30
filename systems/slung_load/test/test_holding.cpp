// A grand piano at rest: where the aircraft are, and the gain that keeps it there.
#include "slung_load/holding.h"
#include "slung_load/hover_gain.h"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace slung_load;
using namespace slung_load::whole;

struct Holding : ::testing::Test
{
  Vehicle vehicle = Vehicle::load(GRAND_FILE);
  Model   model{vehicle};
  LoadShape shape = LoadShape::load(GRAND_FILE);

  /// On its side between walls 1.5 m apart, else in a hall.
  HoldAsk ask(double roll_deg, std::optional<double> width = {}, double reach = 0) const
  {
    HoldAsk asked{.attitude = Eigen::AngleAxisd(roll_deg * std::numbers::pi / 180, Vec3::UnitX()) * vehicle.load_lies, .position = Vec3(0, 0, 2),
            .shape = shape, .reach = reach};
    if (width || roll_deg > 85) {
      asked.room = Room::passage(width.value_or(1.5));
    }
    asked.position.y() = -shape.reach(asked.attitude, Vec3::UnitY()).mean();
    return asked;
  }
  RestingAir jets() const
  {
    const auto room = std::make_shared<RoomAir>(vehicle, RoomAirConfig{.shape = shape});
    return [room](const World& x) {
      AirScene   scene;
      const auto moving = [](const Body& b) { return Moving{b.p, b.v, b.q, b.w}; };
      scene.load = moving(x.load);
      for (int i = 0; i < 4; ++i) {
        scene.uav[i] = moving(x.uav[i]), scene.thrust[i] = x.push[i].thrust;
      }
      return room->onLoad(scene);
    };
  }
};

TEST_F(Holding, AtEveryRollItIsHeldBetweenWallsAndNothingMoves)
{
  for (const double roll : {0.0, 30.0, 60.0, 90.0}) {
    const auto found = holds(vehicle, this->ask(roll), 24, 1);
    ASSERT_FALSE(found.empty()) << roll;
    for (const Hold& hold : found) {
      const Model::Rates rates = model.rates(hold.knot.x, hold.knot.u, {});
      EXPECT_LT(rates.load.v.norm(), 1e-6) << roll;
      EXPECT_LT(rates.load.w.norm(), 1e-6) << roll;
      for (int i = 0; i < 4; ++i) {
        EXPECT_LT(rates.uav[i].v.norm(), 1e-6) << roll;
        EXPECT_LT(rates.uav[i].w.head<2>().norm(), 1e-5) << roll;
        EXPECT_GE(hold.pulls.col(i).norm(), 3.95) << roll;
        if (roll > 85) {
          EXPECT_LE(std::abs(hold.knot.x.uav[i].p.y()) + vehicle.span() / 2, 0.76) << roll;
        }
        for (int j = 0; j < i; ++j) {
          EXPECT_GE((hold.knot.x.uav[i].p - hold.knot.x.uav[j].p).norm(), vehicle.span() + 0.08) << roll;
        }
      }
    }
  }
}

TEST_F(Holding, ACorridorNarrowerThanAnAircraftHoldsNothing)
{
  EXPECT_TRUE(holds(vehicle, this->ask(90, 0.7), 12, 1).empty());
}

TEST_F(Holding, UnderTheJetsTheLoadRestsAsWell)
{
  HoldAsk asked = this->ask(90);
  asked.air = this->jets();
  const auto found = holds(vehicle, asked, 24, 1);
  ASSERT_FALSE(found.empty());
  const Hold& hold = found.front();
  const Push  felt = asked.air(hold.knot.x);
  EXPECT_LT((felt.force - hold.air.force).norm(), 0.06);
  // what the four pulls and the air leave of the weight
  EXPECT_LT((hold.pulls.rowwise().sum() + hold.air.force - Vec3(0, 0, vehicle.load_mass * vehicle.gravity)).norm(), 1e-6);
}

TEST_F(Holding, TheGainBringsItBackFlatAndOnItsSide)
{
  for (const double roll : {0.0, 90.0}) {
    const auto found = holds(vehicle, this->ask(roll), 12, 1);
    ASSERT_FALSE(found.empty());
    const Knot&     rest = found.front().knot;
    const HoverGain gain = hoverGain(slopes(model, rest, {}), {});
    EXPECT_LT(gain.slowest, 1.0) << roll;
    World x = rest.x;
    x.load.p += Vec3(0.02, 0.03, -0.02);
    x.load.q = x.load.q * turnBy(Vec3(0.03, -0.02, 0.02));
    for (int k = 0; k < 2400; ++k) {  // 12 s
      x = model.step(x, rest.u - gain.x * errorOf(x, rest.x), {}, kDesignStep, kInnerSteps);
    }
    EXPECT_LT(errorOf(x, rest.x).head<3>().norm(), 0.002) << roll;
  }
}

TEST_F(Holding, DoublingFindsWhatManyStepsBackDo)
{
  const Knot   rest = holds(vehicle, this->ask(90), 12, 1).front().knot;
  const Slopes s = slopes(model, rest, {});
  const Weights weights;
  const HoverGain gain = hoverGain(s, weights);
  Error    q;
  Commands r, slew;
  costs(weights, q, r, slew);
  const double tight = 1 / (weights.tension * weights.tension);
  Eigen::MatrixXd cross = Eigen::MatrixXd::Zero(kU, kX), p = Eigen::MatrixXd::Zero(kX, kX), k;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) {
      cross(3 * i + j, uavAt(i) + 10 + j) = -slew[3 * i + j];
    }
  }
  for (int step = 0; step < 4000; ++step) {
    Eigen::MatrixXd huu = s.u.transpose() * p * s.u;
    huu.diagonal() += r + slew;
    const Eigen::MatrixXd hux = s.u.transpose() * p * s.x + cross;
    k = huu.llt().solve(hux);
    Eigen::MatrixXd next = s.x.transpose() * p * s.x - hux.transpose() * k + tight * s.pull_x.transpose() * s.pull_x;
    next.diagonal() += q;
    p = 0.5 * (next + next.transpose());
  }
  EXPECT_LT((k - gain.x).cwiseAbs().maxCoeff(), 1e-5 * gain.x.cwiseAbs().maxCoeff());
}

TEST_F(Holding, ATableGoesFromStopToStopAndRefusesThoseOutOfOrder)
{
  const Hold a = holds(vehicle, this->ask(80), 12, 1).front();
  const auto b = holdNear(vehicle, this->ask(78), a.pulls);
  ASSERT_TRUE(b);
  const HoverTable table(vehicle, {{0.0, a.knot}, {1.0, b->knot}});
  EXPECT_LT(errorOf(table.at(-1.0).x, a.knot.x).norm(), 1e-9);
  EXPECT_LT(errorOf(table.at(2.0).x, b->knot.x).norm(), 1e-9);
  EXPECT_NEAR(rotationVector(a.knot.x.load.q.conjugate() * table.at(0.5).x.load.q).norm(), std::numbers::pi / 180, 1e-6);
  EXPECT_NEAR(table.at(0.5).x.load.w.norm(), 2 * std::numbers::pi / 180, 1e-6);
  EXPECT_THROW(HoverTable(vehicle, {{1.0, a.knot}, {0.0, b->knot}}), std::invalid_argument);
  EXPECT_THROW(HoverTable(vehicle, {}), std::invalid_argument);
}

TEST_F(Holding, NoDraftNoSwayAndTwiceTheDraftTwiceTheSwayOrMore)
{
  const Hold      hold = holds(vehicle, this->ask(90), 12, 1).front();
  const HoverGain gain = hoverGain(slopes(model, hold.knot, {}), {});
  const auto      sway = [&](double draft) {
    return expectedSway(vehicle, hold, gain.x, gain.d, {.shape = shape, .draft = draft}, 1.0, 0.39);
  };
  EXPECT_EQ(sway(0.0).corner, 0.0);
  EXPECT_GT(sway(0.5).corner, 0.0);
  for (const double more : {sway(1.0).corner / sway(0.5).corner, sway(1.0).aircraft[2] / sway(0.5).aircraft[2]}) {  // a wind presses with its square, a jet beside it in proportion
    EXPECT_GE(more, 2.0 - 1e-6);
    EXPECT_LE(more, 4.0);
  }
  const Sway shaken = expectedSway(vehicle, hold, gain.x, gain.d, {.shape = shape, .turbulence = 0.25}, 1.0, 0.39);
  EXPECT_GT(shaken.corner, 0.0);  // the jets shake it without any draft
  EXPECT_GE(shaken.corner_any, shaken.corner);
  // with a law that feels only what goes into a face, a jet along it shakes it as well, and by the size that the shakes have
  const Sway along = expectedSway(vehicle, hold, gain.x, gain.d, {.shape = shape, .face_law = "normal_wind", .turbulence = 0.25}, 1.0, 0.39);
  EXPECT_GT(along.corner, 0.2 * shaken.corner);
}

TEST_F(Holding, SafetyFallsWithTheWindAndWithTheWallsAndSaysWhatComesFirst)
{
  const Hold      hold = holds(vehicle, this->ask(90), 12, 1).front();
  const HoverGain gain = hoverGain(slopes(model, hold.knot, {}), {});
  const auto      safety = [&](double draft, const std::optional<Room>& room) {
    return safetyOf(vehicle, hold, shape, room, expectedSway(vehicle, hold, gain.x, gain.d, {.shape = shape, .draft = draft}, 1.0, 0.39));
  };
  EXPECT_GT(safety(0.2, {}).index, safety(1.0, {}).index);
  EXPECT_GE(safety(0.5, {}).index, safety(0.5, Room::passage(1.5)).index);
  EXPECT_LT(safety(0.5, Room::passage(0.9)).index, 0.0);  // it does not fit
  EXPECT_NE(std::string(safety(0.5, Room::passage(0.9)).what).find("wall"), std::string::npos);
}

TEST(RoomTest, WallsAreWhereTheyAre)
{
  EXPECT_NEAR(Room::passage(1.5).gap({3, 0.5, 1}), 0.25, 1e-12);
  EXPECT_NEAR(Room::passage(1.5).gap({3, -0.85, 1}), -0.1, 1e-12);
  const Room corner = Room::corner(2.0);
  EXPECT_NEAR(corner.gap({1, 1, 0}), 1.0, 1e-12);           // as far from the outer walls,
  EXPECT_NEAR(corner.gap({0.3, 0.4, 0}), 0.5, 1e-12);       // and here from the inner edge
  EXPECT_NEAR(corner.gap({-3, 0.2, 0}), 0.2, 1e-12);
  EXPECT_LT(corner.gap({-1, -1, 0}), 0.0);
  EXPECT_NEAR(Room::square(4.0).gap({1.5, 0, 0}), 0.5, 1e-12);
  EXPECT_EQ(corner.toWalls({1.5, 1.5, 0}).size(), 5u);  // the inner edge is one and not two
}

TEST(RoomTest, AnEdgeOfTheRoomThatSticksIntoASideOfTheLoadIsFound)
{
  const LoadShape          plank = LoadShape::box({2.0, 0.4, 0.3});
  const Eigen::Quaterniond across(Eigen::AngleAxisd(-std::numbers::pi / 4, Vec3::UnitZ()));
  const Room               corner = Room::corner(2.0);
  const auto               gap = [&](double at) { return corner.gap(plank.shadow({at, at, 0}, across)); };
  EXPECT_NEAR(gap(0.4), 0.4 * std::numbers::sqrt2 - 0.2, 1e-9);  // its corners are farther from any wall
  EXPECT_LT(gap(0.1), 0.0);
}

}  // namespace
