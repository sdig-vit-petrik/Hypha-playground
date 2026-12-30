// The stroke that catches and throws in one, how it is aimed while the ball is in the net, and what of it holds whatever is asked for.

#include "rally.h"

#include "play_catch/guide.h"

#include <hypha/hypha.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <future>
#include <memory>

namespace {

using namespace play_catch;

const Setup          kSetup = Setup::load(STROKE_WORLD_FILE);
const Gains          kGains = Gains::load(FLIGHT_FILE);
const FlowTuning     kFlow = FlowTuning::load(FLOW_FILE);
const Stroke::Values kValues = Stroke::load(STROKE_FILE);

double apart(const Pose& a, const Pose& b)
{
  return (a.middle - b.middle).norm() + (a.lean - b.lean).norm() + std::abs(a.radius - b.radius);
}

const Motion kWaiting{{kSetup.wait + Vec3(0, 0, 0.375), Vec2::Zero(), 0.9 * tautRadius(kSetup)}, {}, {}};

/// Eigen's vectors are not made zero by {}. What was in the memory went into the aim, and on some machines all throws of a game went wide.
TEST(FlowPlanner, BeginsWithoutAPullWhateverWasInItsMemory)
{
  alignas(FlowPlanner) std::array<std::byte, sizeof(FlowPlanner)> memory;
  memory.fill(std::byte{0x40});
  auto* const planner = std::construct_at(reinterpret_cast<FlowPlanner*>(memory.data()), kSetup, kFlow, FlowPlanner::Drawer());
  for (const Vec3& calm : planner->calm()) {
    EXPECT_EQ(calm, Vec3::Zero());
  }
  std::destroy_at(planner);
}

/// So it may be drawn anew at any moment and nothing jumps.
TEST(Stroke, DrawnAgainFromAPointOnItIsTheSame)
{
  const Stroke stroke(kSetup, kValues);
  const Vec2   place(0.3, -0.4);
  const Course whole = stroke.from(0.0, kWaiting, 0.9, place, {});
  for (const double t : {0.3, 0.8, 1.0, 1.4}) {
    const Course rest = stroke.from(t, whole.at(t), 0.9, place, {});
    EXPECT_NEAR(rest.end(), whole.end(), 1e-9);
    for (double s = t; s < whole.end(); s += 0.05) {
      EXPECT_LT(apart(rest.at(s).pose, whole.at(s).pose), 1e-6) << t << " " << s;
    }
  }
}

TEST(Stroke, APushMakesTheNetGoSoMuchFaster)
{
  const Stroke stroke(kSetup, kValues);
  const Course one = stroke.from(0.0, kWaiting, 0.9, Vec2::Zero(), {}), other = stroke.from(0.0, kWaiting, 0.9, Vec2::Zero(), {.velocity = Vec2(0.2, 0.1)});
  const double throws = 0.9 + stroke.throws();
  const Vec3   more = other.at(throws).velocity.middle - one.at(throws).velocity.middle;
  EXPECT_NEAR(more.x(), 0.2, 1e-6);
  EXPECT_NEAR(more.y(), 0.1, 1e-6);
  EXPECT_NEAR(more.z(), 0.0, 1e-6);
}

/// So the net does not go up beside the ball that it has thrown.
TEST(Course, StopsToClimbFirst)
{
  const Motion going{{Vec3(0, 0, 2), Vec2(0.4, 0), 1.0}, {Vec3(1.2, 0.3, 2), Vec2(-0.4, 0), 1.5}, {Vec3(1, 0, -1), Vec2::Zero(), 0}};
  const Pose   held{Vec3::Zero(), Vec2(-0.3, 0), 1.1};
  Course       both(0.0, going), first(0.0, going);
  both.rest(1.3, held);
  first.rest(1.3, held, 0.9);
  EXPECT_NEAR(first.end(), 1.3, 1e-9);
  for (double t = 0; t < 1.3; t += 0.05) {
    Pose off = first.at(t).pose - both.at(t).pose;
    off.middle.z() = 0;
    EXPECT_LT(apart(off, Pose{}), 1e-9) << t;
    if (t > 0.9) {
      EXPECT_NEAR(first.at(t).velocity.middle.z(), 0.0, 1e-9);
      EXPECT_LT(first.at(t).pose.middle.z(), both.at(t).pose.middle.z() - 0.2);
    }
  }
}

TEST(Guide, AFileThatIsWrongIsAnErrorOfTheConfiguration)
{
  EXPECT_THROW(Guide::load(FLOW_FILE), hypha::ConfigError);
  EXPECT_THROW(Stroke::load(FLOW_FILE), hypha::ConfigError);
  const auto steps = Guide::load(STROKE_FILE);
  ASSERT_FALSE(steps.empty());
  EXPECT_TRUE(std::ranges::is_sorted(steps, {}, &Guide::Step::at));
}

/// Whatever is drawn: what leaves the limits is not flown, and what is flown instead ends at rest.
TEST(Stroke, WhateverIsDrawnTheAircraftStayAwayFromTheKid)
{
  const auto drawn = [](const Vec3& velocity) {
    return FlowPlanner::Drawer([velocity](const FlowPlanner::Known& known, const FlowPlanner& planner) -> std::optional<Course> {
      Course course(known.time, planner.course().at(known.time));
      return course.carry(velocity, 0.4).rest(0.8, planner.waiting());
    });
  };
  std::vector<std::future<double>> games;
  for (const Vec3& velocity : {Vec3(4, 0, 0), Vec3(3, 1, 2), Vec3(1.5, 0, -2), Vec3(std::nan(""), 0, 0)}) {
    games.push_back(std::async(std::launch::async, [&drawn, velocity] {
      Game<FlowPlanner> game(kSetup, kGains, FlowPlanner(kSetup, kFlow, drawn(velocity)), everything(1));
      game.play(2, 20.0);
      double nearest = 9;
      for (const Score& score : game.kid.scores()) {
        nearest = std::min(nearest, score.nearest_kid);
      }
      return nearest;
    }));
  }
  for (auto& game : games) {
    EXPECT_GE(game.get(), 2.5);
  }
}

/// A part of what play_tosses measures over a thousand throws.
TEST(Stroke, CatchesAndThrowsBack)
{
  std::vector<std::future<std::vector<Score>>> rallies;
  for (unsigned seed = 1; seed <= 6; ++seed) {
    rallies.push_back(std::async(std::launch::async, [seed] {
      Game<FlowPlanner> game(kSetup, kGains, FlowPlanner(kSetup, kFlow, FlowPlanner::Drawer(Thrower(kSetup, STROKE_FILE))), everything(seed));
      game.play(5);
      return game.kid.scores();
    }));
  }
  int back = 0, touched = 0;
  for (auto& rally : rallies) {
    const std::vector<Score> scores = rally.get();
    ASSERT_EQ(scores.size(), 5U);
    for (const Score& score : scores) {
      back += score.returned;
      touched += score.crash;
      EXPECT_TRUE(score.caught);
      EXPECT_GE(score.nearest_kid, 2.5);
    }
  }
  RecordProperty("back_of_30", back);
  EXPECT_GE(back, 24);
  EXPECT_LE(touched, 3);
}

/// Nobody caught it: it came down far behind the kid and hopped on. How far it missed is still known, and the next throw is aimed by it.
TEST(Stroke, AThrowThatNobodyCaughtTeachesHowFarItMissed)
{
  FlowPlanner        planner(kSetup, kFlow, FlowPlanner::Drawer([](const FlowPlanner::Known&, const FlowPlanner&) { return std::optional<Course>(); }));
  FlowPlanner::Known known;
  for (int i = 0; i < kAircraft; ++i) {
    known.aircraft[i].position = placeOf(kSetup, planner.waiting(), i);
  }
  const auto go = [&](Flight ball, bool flies, double length) {
    known.ball.flights += flies;
    known.ball.flying = flies;
    for (const double from = known.time; known.time < from + length - 1e-9 && ball.position.z() > 0;) {
      known.time += 0.02;
      if (flies) {
        ball.fly(kSetup, 0.02);
      }
      known.ball.time = known.time;
      known.ball.ball = ball;
      planner.step(known);
    }
    return ball;
  };
  const Vec3 pocket = kSetup.wait - Vec3(0, 0, 0.2), chest = kSetup.kid.chest() + Vec3(0.7, 0, 0);
  known.meet = Crossing{1.0, Vec2::Zero(), 0.01 * Eigen::Matrix2d::Identity()};
  go({Vec3(5, 0, 1.3), Vec3::Zero()}, false, 0.1);
  go({Vec3(5, 0, 1.3), Vec3(-4.9, 0, 5.6)}, true, 0.9);
  known.meet.reset();
  go({pocket, Vec3::Zero()}, false, 0.6);
  Vec3 velocity(5, 0, 4);  // such that it comes down there
  for (int k = 0; k < 20; ++k) {
    velocity.x() += chest.x() - fall(kSetup, {pocket, velocity}, chest.z())->x();
  }
  const Flight down = go({pocket, velocity}, true, 3.0);
  go({down.position + Vec3(0, 0, 0.2), Vec3(1.5, 0, 2)}, true, 0.3);  // it hops
  go({Vec3(7, 0, 0.05), Vec3::Zero()}, false, 0.2);
  ASSERT_TRUE(planner.miss());
  EXPECT_NEAR(planner.miss()->x(), 0.7, 0.2);
  EXPECT_NEAR(planner.miss()->y(), 0.0, 0.05);
}

/// The kid missed it: it bounces at the kid's feet, and that is no throw to go for.
TEST(BallTracker, ABallThatHopsOnTheGroundHasNotBeenThrown)
{
  BallTracker  tracker(kSetup);
  double       time = 0;
  const auto   go = [&](double length, const auto& where, double push) {
    for (const double from = time; time < from + length; time += 0.005) {
      tracker.push(time, push);
      if (std::lround(time / 0.005) % 4 == 0) {
        Ranges ranges;
        std::ranges::transform(kSetup.stations, ranges.begin(), [&](const Vec3& station) { return (where(time - from) - station).norm(); });
        tracker.ranges(time, ranges);
      }
    }
  };
  // it lies in the net, is thrown back, and falls short
  Flight ball{Vec3(0.5, 0, 2.6), Vec3(3.6, 0, 4.0)};
  go(1.0, [&](double) { return ball.position; }, 9.81);
  double flies = 0;
  for (Flight on = ball; on.position.z() > kSetup.ball.radius; flies += 0.005) {
    on.fly(kSetup, 0.005);
  }
  const Flight thrown = ball;
  go(flies, [&](double t) { ball = thrown; ball.fly(kSetup, t); return ball.position; }, 0.1);
  go(0.015, [&](double) { return ball.position; }, 90);
  ASSERT_FALSE(tracker.state().flying);
  ASSERT_LT((ball.position.head<2>() - kSetup.kid.at).norm(), 1.0);
  const int    flights = tracker.state().flights;
  const Flight feet{ball.position, Vec3(1, 0, 2)};
  bool         comes = false;
  go(0.4, [&](double t) { comes |= tracker.crossing(kSetup.wait.z()).has_value(); ball = feet; ball.fly(kSetup, t); return ball.position; }, 0.1);
  EXPECT_GT(tracker.state().flights, flights);
  EXPECT_FALSE(comes);
}

}  // namespace
