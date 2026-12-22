// The whole formation in one process (flight.h), with one set of gains for everything.
#include "flight.h"

#include <gtest/gtest.h>

namespace {

using namespace slung_load;
using test::Conditions;
using test::fly;
using test::Score;

struct FlightTest : ::testing::Test
{
  Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Plan    loop = Plan::load(LOOP_PLAN);
};

void expectALoop(const Score& score)
{
  EXPECT_NEAR(score.turn_deg, 360, 5);
  EXPECT_GT(score.tension_min, 0.0);
  EXPECT_LT(score.error_rms, 0.20);
  EXPECT_LT(score.error_max, 0.50);
  EXPECT_LT(score.error_end, 0.05);
  EXPECT_GT(score.separation_min, 0.8);
  EXPECT_LT(score.saturated_max, 0.05);
}

TEST_F(FlightTest, AHoverHoldsAndComesBackFrom20CmBeside)
{
  const Plan  hover = Plan::hover(vehicle, {0, 0, 5});
  const Score still = fly(vehicle, hover, {.after = 5.0});
  EXPECT_LT(still.error_max, 0.005);
  const Score beside = fly(vehicle, hover, {.after = 5.0, .beside = {0.12, 0.1, 0.12}});
  EXPECT_LT(beside.error_end, 0.01);
  EXPECT_GT(beside.tension_min, 1.0);
}

TEST_F(FlightTest, TheLoop)
{
  const Score score = fly(vehicle, loop);
  expectALoop(score);
  EXPECT_LT(score.heading_end_deg, 10);
}

// At the size of wall-clock time a double resolves 0.2 us. After two missed steps the prediction crosses a knot of the last
// solution, and has to get past it whichever way the times are rounded.
TEST_F(FlightTest, MissedStepsAtWallClockTimeArePredictedOver)
{
  const Plan   hover = Plan::hover(vehicle, {0, 0, 5});
  const double start = 1.79e9;
  for (int first = -2; first < 10; ++first) {
    FormationPilot pilot(vehicle);
    for (const int n : {first, first + 3}) {
      const double now = start + n * 0.05;
      EXPECT_TRUE(pilot.step(now, now, hover.state(0), hover, start)) << first;
    }
  }
}

TEST_F(FlightTest, TheWayBack)
{
  const Score score = fly(vehicle, Plan::load(BACK_PLAN));
  EXPECT_LT(score.error_max, 0.05);
  EXPECT_LT(score.error_end, 0.005);
  EXPECT_GT(score.tension_min, 4.0);
}

TEST_F(FlightTest, TheLoopWithAStepOfTheMpcMissedNearTheTop)
{
  expectALoop(fly(vehicle, loop, {.missed = {128}}));
}

TEST_F(FlightTest, TheLoopWithTrajectoriesThatArriveJustInTime)
{
  expectALoop(fly(vehicle, loop, {.arrival = 0.049}));
}

TEST_F(FlightTest, TheLoopLongAfterTheClockStarted)
{
  expectALoop(fly(vehicle, loop, {.start = 1.79e9}));
}

}  // namespace
