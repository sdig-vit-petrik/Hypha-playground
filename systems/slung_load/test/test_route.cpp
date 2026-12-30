// The way of a grand piano and of the four who carry it: what a step does, and what a route promises.
#include "slung_load/hover_gain.h"
#include "slung_load/route.h"

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>

namespace {

using namespace slung_load;
using namespace slung_load::whole;

struct RouteTest : ::testing::Test
{
  Vehicle       vehicle = Vehicle::load(GRAND_FILE);
  LoadShape     shape = LoadShape::load(GRAND_FILE);
  RoomAirConfig wind{.shape = shape, .draft = 0.5, .turbulence = 0.25};
  RoomAir       air{vehicle, wind};
  Weights       weights = [] {
    Weights w = sailWeights();
    w.load_p = w.gentle;
    return w;
  }();

  /// On its side, in the middle of a passage along x.
  HoldAsk ask(double width) const
  {
    HoldAsk asked{.attitude = Eigen::AngleAxisd(std::numbers::pi / 2, Vec3::UnitX()) * vehicle.load_lies, .position = Vec3(0, 0, 3), .shape = shape, .room = Room::passage(width)};
    asked.air = [this](const World& x) {
      const auto moving = [](const Body& b) { return Moving{b.p, b.v, b.q, b.w}; };
      AirScene   scene;
      scene.load = moving(x.load);
      for (int i = 0; i < kUavs; ++i) {
        scene.uav[i] = moving(x.uav[i]), scene.thrust[i] = x.push[i].thrust;
      }
      return air.meanOnLoad(scene);
    };
    return asked;
  }
  double middle() const { return -shape.reach(this->ask(2).attitude, Vec3::UnitY()).mean(); }
  Sway   sway(const Hold& hold) const
  {
    const HoverGain gain = hoverGain(slopes(Model(vehicle), hold.knot, {.force = hold.air.force}), weights);
    return expectedSway(vehicle, hold, gain.x, gain.d, wind, 1.0, 0.39);
  }
  RouteAsk way(double width, double far) const
  {
    return {.hold = this->ask(width), .start = {{0, this->middle()}, 0}, .goal = {{far, this->middle()}, 0}, .sway = [this](const Hold& hold) { return this->sway(hold); },
            .safe = 5.0, .budget = 200};
  }
  /// N and N m, that the pulls, the weight and the air leave over.
  double unbalanced(const Hold& hold) const
  {
    Vec3 force = hold.air.force - Vec3(0, 0, vehicle.load_mass * vehicle.gravity), torque = hold.air.torque;
    for (int i = 0; i < kUavs; ++i) {
      force += hold.pulls.col(i), torque += (hold.knot.x.load.q * vehicle.load_hooks[i]).cross(hold.pulls.col(i));
    }
    return force.norm() + torque.norm();
  }
};

TEST_F(RouteTest, UphillNoneGetsWorseTheBestGetsMuchBetterAndAllStillRest)
{
  HoldAsk here = this->ask(2.0);
  here.position.y() = this->middle();
  const SwayOf of = [this](const Hold& hold) { return this->sway(hold); };
  double       best_before = 0, best_after = 0;
  for (const Hold& hold : holds(vehicle, here, 16, 1)) {
    const auto before = judged(vehicle, here, hold, of);
    if (!before) {
      continue;
    }
    const Held after = safest(vehicle, here, *before, of, 12, 0.3, 9.0);
    best_before = std::max(best_before, before->safety.index), best_after = std::max(best_after, after.safety.index);
    EXPECT_GE(after.safety.index, before->safety.index);
    EXPECT_NEAR(after.safety.index, judged(vehicle, here, after.hold, of)->safety.index, 1e-9);
    EXPECT_LT(this->unbalanced(after.hold), 0.1);
  }
  EXPECT_GT(best_after, best_before + 2.0);
}

TEST_F(RouteTest, EveryStopOfARouteIsAsSafeAsWasAskedAndNobodyJumps)
{
  const RouteAsk asked = this->way(2.2, 1.0);
  const Route    route = findRoute(vehicle, asked);
  ASSERT_FALSE(route.stops.empty()) << route.why;
  EXPECT_NEAR(route.stops.front().pose.position.x(), 0.0, 1e-12);
  EXPECT_NEAR(route.stops.back().pose.position.x(), 1.0, 0.11);
  double worst = 1e9;
  for (size_t k = 0; k < route.stops.size(); ++k) {
    const Stopover& stop = route.stops[k];
    worst = std::min(worst, judged(vehicle, askAt(asked.hold, stop.pose), stop.held.hold, asked.sway)->safety.index);
    for (int i = 0; k > 0 && i < kUavs; ++i) {
      EXPECT_LT((stop.held.hold.knot.x.uav[i].p - route.stops[k - 1].held.hold.knot.x.uav[i].p).norm(), 0.31);
    }
  }
  EXPECT_GE(worst, asked.safe);
  EXPECT_NEAR(worst, route.worst, 1e-9);
}

TEST_F(RouteTest, SmoothingTakesTheKinksAndLeavesItSafe)
{
  const RouteAsk asked = this->way(2.2, 1.0);
  Route          rough = findRoute(vehicle, asked);
  ASSERT_GT(rough.stops.size(), 6u);
  Stopover& bent = rough.stops[rough.stops.size() / 2];  // 6 cm aside
  bent.pose.position.y() += 0.06;
  bent.held = judged(vehicle, askAt(asked.hold, bent.pose), restingNear(vehicle, askAt(asked.hold, bent.pose), bent.held.hold.pulls), asked.sway).value();
  const Route smooth = smoothed(vehicle, asked, rough, 30);
  const auto  kink = [](const Route& route) {  // m, by which an aircraft is off the middle between its neighbours in time
    double most = 0;
    for (size_t n = 1; n + 1 < route.stops.size(); ++n) {
      for (int i = 0; i < kUavs; ++i) {
        const auto at = [&](size_t k) { return route.stops[k].held.hold.knot.x.uav[i].p; };
        most = std::max(most, (at(n) - (at(n - 1) + at(n + 1)) / 2).norm());
      }
    }
    return most;
  };
  EXPECT_GT(kink(rough), 0.05);
  EXPECT_LT(kink(smooth), 0.2 * kink(rough));
  EXPECT_GE(smooth.worst, asked.safe);
  EXPECT_EQ(smooth.stops.size(), rough.stops.size());
  EXPECT_LT((smooth.stops.front().held.hold.pulls - rough.stops.front().held.hold.pulls).norm(), 1e-12);
  for (const Stopover& stop : smooth.stops) {
    EXPECT_LT(this->unbalanced(stop.held.hold), 0.1);
  }
}

TEST_F(RouteTest, WhereItDoesNotFitItSaysSo)
{
  const Route narrow = findRoute(vehicle, this->way(1.0, 1.0));  // 0.95 m of piano
  EXPECT_TRUE(narrow.stops.empty());
  EXPECT_STREQ(narrow.why, "blocked");
  RouteAsk more = this->way(1.6, 1.0);
  more.safe = 50;  // nothing is that safe
  EXPECT_STREQ(findRoute(vehicle, more).why, "start");
}

TEST(InParallel, EachIsCalledOnce)
{
  std::vector<std::atomic<int>> calls(100);
  inParallel(100, [&](int k) { ++calls[static_cast<size_t>(k)]; });
  EXPECT_TRUE(std::ranges::all_of(calls, [](const auto& each) { return each == 1; }));
  inParallel(0, [](int) { FAIL(); });
}

}  // namespace
