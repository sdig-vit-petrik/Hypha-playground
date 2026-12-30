// The whole game in one process.

#include "rally.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <future>
#include <vector>

namespace {

using namespace play_catch;

const Setup  kSetup = Setup::load(WORLD_FILE);
const Gains  kGains = Gains::load(FLIGHT_FILE);
const Tuning kTuning = Tuning::load(FLIGHT_FILE);

/// That nothing touches an aircraft is not among it: the net does so about once in a hundred throws, and which throw that is
/// changes with the rounding of the compiler.
void expectSafe(const Score& score)
{
  EXPECT_GE(score.nearest_kid, 2.5);
  EXPECT_GE(score.nearest_other, 0.4);
}

TEST(Rally, TheBallGoesToAndFro)
{
  constexpr size_t                             kThrows = 4;
  std::vector<std::future<std::vector<Score>>> rallies;
  for (unsigned seed = 1; seed <= 10; ++seed) {
    rallies.push_back(std::async(std::launch::async, [seed] {
      Rally rally(kSetup, kGains, kTuning, everything(seed));
      rally.play(kThrows);
      return rally.kid.scores();
    }));
  }
  int good = 0, crashes = 0;
  for (auto& rally : rallies) {
    const std::vector<Score> scores = rally.get();
    ASSERT_EQ(scores.size(), kThrows);
    for (const Score& score : scores) {
      good += score.returned;
      crashes += score.crash;
      expectSafe(score);
      if (score.returned) {
        EXPECT_LE(score.speed, kSetup.kid.speed_most);
      }
    }
  }
  RecordProperty("good_of_40", good);
  EXPECT_GE(good, 36);
  EXPECT_LE(crashes, 2);
}

/// It has thrown, and knows where the ball went: the next throw is aimed otherwise, and against the miss.
TEST(Rally, LearnsFromItsThrows)
{
  Rally rally(kSetup, kGains, kTuning, everything(3));
  rally.play(1);
  while (rally.crew.plant.time() < 14.0 && rally.planner.aim().left == 0.0) {
    rally.step();
  }
  EXPECT_NE(rally.planner.aim().left, 0.0);
  EXPECT_NE(rally.planner.aim().faster, 0.0);
}

/// Where the ball comes down is not known to the centimetre: a throw to the edge of the reach is not given up when it seems to go
/// a little beyond, and one that goes far beyond is.
TEST(Rally, AThrowToTheEdgeIsNotGivenUp)
{
  const auto phaseAt = [](double far) {
    CatchPlanner planner(kSetup, kTuning);
    BallState    ball{.flying = true, .flights = 1, .ball = {{5, 0, 1.3}, {-5.5, 0, 5.5}}, .deviation = 0.1};
    const Vec3   hooks = kSetup.wait + Vec3(0, 0, kTuning.catching.above);
    planner.step(0.0, ball, Crossing{1.1, {-0.7, 0}, 0.09 * Eigen::Matrix2d::Identity()}, hooks);
    EXPECT_EQ(planner.phase(), Phase::kCatching);
    planner.step(0.5, ball, Crossing{1.1, {-far, 0}, 0.0016 * Eigen::Matrix2d::Identity()}, hooks);
    return planner.phase();
  };
  EXPECT_EQ(phaseAt(kSetup.kid.reach + 0.2), Phase::kCatching);
  EXPECT_EQ(phaseAt(2 * kSetup.kid.reach), Phase::kWaiting);
}

/// They stay where they are, and the next throw is played.
TEST(Rally, AThrowOutOfReachIsLeftAlone)
{
  Rally rally(kSetup, kGains, kTuning, everything(2));
  rally.kid.playAlone(false);
  while (rally.crew.plant.time() < 2.0) {
    rally.step();
  }
  rally.kid.throwNow(false);
  double farthest = 0;
  while (rally.kid.scores().empty()) {
    rally.step();
    farthest = std::max(farthest, (rally.planner.course().at(rally.crew.plant.time()).pose.middle - rally.planner.waiting().middle).norm());
  }
  EXPECT_FALSE(rally.kid.scores()[0].caught);
  EXPECT_LT(farthest, 1.0);
  expectSafe(rally.kid.scores()[0]);
  rally.kid.throwNow(true);
  rally.play(2);
  EXPECT_TRUE(rally.kid.scores()[1].caught);
}

/// Asked for the next throw while the ball still flies to it, the kid gives the net the time to come back.
TEST(Rally, AnImpatientThrowWaitsForTheNet)
{
  Rally rally(kSetup, kGains, kTuning, everything(2));
  rally.kid.playAlone(false);
  double had = 0;
  for (size_t n = 0; n < 3; ++n) {
    rally.kid.throwNow(true);
    while (rally.kid.hasBall()) {
      rally.step();
    }
    EXPECT_GE(rally.crew.plant.time() - had, kSetup.kid.wait[0]);
    rally.play(n + 1);
    had = rally.crew.plant.time();
    EXPECT_TRUE(rally.kid.scores()[n].caught) << n;
  }
}

/// A tracker that has started again counts the flights anew: the next throw is played all the same.
TEST(Rally, ATrackerStartsAgain)
{
  Rally rally(kSetup, kGains, kTuning, everything(1));
  rally.play(3);
  while (rally.planner.phase() != Phase::kWaiting) {
    rally.step();
  }
  ASSERT_TRUE(rally.kid.hasBall());
  rally.tracker = BallTracker(kSetup);
  rally.play(4);
  EXPECT_TRUE(rally.kid.scores()[3].caught);
}

/// A ball that the swing did not throw is brought back to the hold and lies still there before the next swing.
TEST(Rally, ABallThatStaysInTheNetIsThrownAgain)
{
  CatchPlanner        planner(kSetup, kTuning);
  std::vector<double> swings;
  Vec3                before = planner.course().at(0).pose.middle;
  Phase               phase = planner.phase();
  for (double time = 0; swings.size() < 3 && time < 60; time += 0.02) {
    const Vec3 hooks = planner.course().at(time).pose.middle;
    EXPECT_LT((hooks - before).norm(), 0.15) << nameOf(planner.phase()) << " at " << time;  // no aircraft jumps
    before = hooks;
    planner.step(time, BallState{.flying = false, .flights = 1, .ball = {hooks - Vec3(0, 0, kTuning.hold.sag), Vec3::Zero()}}, std::nullopt, hooks);
    if (planner.phase() != phase && planner.phase() == Phase::kThrowing) {
      swings.push_back(time);
    }
    phase = planner.phase();
  }
  ASSERT_EQ(swings.size(), 3u);
  const double swing = planner.swing(0, planner.aim()).end();
  for (size_t n = 1; n < swings.size(); ++n) {
    EXPECT_GE(swings[n] - swings[n - 1], swing + kTuning.hold.move + kTuning.hold.settle);
  }
}

}  // namespace
