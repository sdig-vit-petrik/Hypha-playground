// The whole game in one process.

#include "rally.h"

#include <gtest/gtest.h>

#include <algorithm>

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
  int good = 0;
  for (unsigned seed = 1; seed <= 2; ++seed) {
    Rally rally(kSetup, kGains, kTuning, everything(seed));
    rally.play(5);
    ASSERT_EQ(rally.kid.scores().size(), 5);
    for (const Score& score : rally.kid.scores()) {
      good += score.returned;
      expectSafe(score);
      if (score.returned) {
        EXPECT_LE(score.speed, 8.0);
      }
    }
  }
  EXPECT_GE(good, 9);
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

/// They stay where they are, and the next throw is played.
TEST(Rally, AThrowOutOfReachIsLeftAlone)
{
  Rally rally(kSetup, kGains, kTuning, everything(1));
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

}  // namespace
