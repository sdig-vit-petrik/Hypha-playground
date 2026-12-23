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

void expectSafe(const Score& score)
{
  EXPECT_FALSE(score.crash);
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
  int good = 0;
  for (auto& rally : rallies) {
    const std::vector<Score> scores = rally.get();
    ASSERT_EQ(scores.size(), kThrows);
    for (const Score& score : scores) {
      good += score.returned;
      expectSafe(score);
      if (score.returned) {
        EXPECT_LE(score.speed, kSetup.kid.speed_most);
      }
    }
  }
  RecordProperty("good_of_40", good);
  EXPECT_GE(good, 36);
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
  EXPECT_TRUE(rally.kid.scores()[1].returned);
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
    EXPECT_TRUE(rally.kid.scores()[n].returned) << n;
  }
}

}  // namespace
