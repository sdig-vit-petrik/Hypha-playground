// The whole formation in one process (flight.h), with one set of gains for everything.
#include "flight.h"

#include <gtest/gtest.h>

#include <cmath>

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
      EXPECT_TRUE(pilot.step(now, now, hover.state(0), hover, start, vehicle.still())) << first;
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

TEST_F(FlightTest, TheLoopWithAnMpcThatStartsAgainNearTheTop)
{
  const Score score = fly(vehicle, loop, {.replaced = 128, .missed = {118, 119, 120, 121, 122, 123, 124, 125, 126, 127}});
  EXPECT_NEAR(score.turn_deg, 360, 5);
  EXPECT_GT(score.tension_min, 0.0);
  EXPECT_LT(score.error_max, 0.50);
  EXPECT_LT(score.error_end, 0.05);
}

TEST_F(FlightTest, AFailedSolveSendsNothingAndTheNextOneIsSound)
{
  FormationPilot pilot(vehicle);
  const Plan     hover = Plan::hover(vehicle, {0, 0, 5});
  ASSERT_TRUE(pilot.step(0.0, 0.0, hover.state(0), hover, 0.0, vehicle.still()));
  State broken = hover.state(0);
  broken[at::velocity] = std::nan("");
  EXPECT_FALSE(pilot.step(0.05, 0.05, broken, hover, 0.0, vehicle.still()));
  const auto ways = pilot.step(0.10, 0.10, hover.state(0), hover, 0.0, vehicle.still());
  ASSERT_TRUE(ways);
  EXPECT_LT(((*ways)[0].knots[0].position - hookOf(vehicle, hover.state(0), 0, vehicle.still()).position).norm(), 0.01);
}

// One iteration of the solver is only as good as its guess: the last solution, moved on by the time that has gone. After two
// missed steps that guess ends 3 cm from the converged solution, one moved by a single step 7 cm, and one not moved 16 cm.
TEST_F(FlightTest, TheGuessMovesOnWithTheTime)
{
  FormationPilot pilot(vehicle);
  const auto     converge = [&](double t, int times) {
    for (int k = 0; k < times; ++k) {
      ASSERT_TRUE(pilot.step(t, t, loop.state(t), loop, 0.0, vehicle.still()));
    }
  };
  converge(6.0, 20);
  converge(6.15, 1);
  const auto once = pilot.solution().knots;
  converge(6.15, 20);
  double off = 0;
  for (int n = 0; n <= FormationMpc::kSteps; ++n) {
    off = std::max(off, part(State(once.x[n] - pilot.solution().knots.x[n]), at::position).norm());
  }
  EXPECT_LT(off, 0.05);
}

TEST_F(FlightTest, TheLoopWithTrajectoriesThatArriveJustInTime)
{
  expectALoop(fly(vehicle, loop, {.arrival = 0.049}));
}

TEST_F(FlightTest, TheLoopLongAfterTheClockStarted)
{
  expectALoop(fly(vehicle, loop, {.start = 1.79e9}));
}

/// On the sensors, with every effect. fly_seeds flies more of them.
struct RealFlightTest : FlightTest, ::testing::WithParamInterface<unsigned>
{
  test::Conditions real{.effects = {.rotor_lag = true, .noise = true, .mismatch = true, .wind = true, .seed = GetParam()},
                        .sensed = true, .hold = 3.0};
  static void expectGood(const Score& score)
  {
    EXPECT_GT(score.tension_min, 0.0);
    EXPECT_LE(score.error_rms, 0.20);
    EXPECT_LE(score.error_max, 0.50);
    EXPECT_GE(score.separation_min, 0.8);
    EXPECT_LE(score.saturated_max, 0.05);
    EXPECT_EQ(score.doubted, 0.0);
  }
};

TEST_P(RealFlightTest, TheLoop)
{
  const Score score = fly(vehicle, loop, real);
  expectGood(score);
  EXPECT_NEAR(score.turn_deg, 360, 5);
  EXPECT_LE(score.error_end, 0.10);
}

TEST_P(RealFlightTest, TheWayBackWithTheSameValues)
{
  expectGood(fly(vehicle, Plan::load(BACK_PLAN), real));
}
// The MPC hears nothing of the load for most of it, and the aircraft fly on along the last paths.
TEST_P(RealFlightTest, HalfASecondWithoutALoadCellInTheLoop)
{
  real.silent = [](double now, test::Part part, int i) { return part == test::Part::cell && i == 0 && now > 5.5 && now < 6.0; };
  expectGood(fly(vehicle, loop, real));
}
INSTANTIATE_TEST_SUITE_P(Seeds, RealFlightTest, ::testing::Values(1U, 6U, 25U));  // 6 and 25 are among the hardest of 1 to 40

/// On the sensors, with every effect, and one thing that goes wrong.
struct FaultFlightTest : FlightTest, ::testing::WithParamInterface<test::Fault>
{
};

TEST_P(FaultFlightTest, NothingIsLostAndItEndsInAHover)
{
  const Plan back = Plan::load(BACK_PLAN), hover = Plan::hover(vehicle, {0, 0, 5});
  for (const unsigned seed : {2U, 8U}) {  // whose cables pull least in the loop
    for (const Plan* plan : GetParam().loop ? std::vector<const Plan*>{&loop} : std::vector<const Plan*>{&back, &hover}) {
      test::Conditions real{.after = plan == &hover ? 10.0 : 5.0,
                            .effects = {.rotor_lag = true, .noise = true, .mismatch = true, .wind = true, .seed = seed},
                            .sensed = true, .hold = 3.0};
      GetParam().happens(real);
      const Score score = fly(vehicle, *plan, real);
      if (GetParam().slack) {
        EXPECT_LT(score.tilt_max_deg, 110) << seed;
      } else {
        EXPECT_GT(score.tension_min, 0.0) << seed;
      }
      if (real.effects.knock) {
        EXPECT_EQ(score.slack_phases, 1) << seed;
      }
      if (real.effects.cell) {
        EXPECT_GT(score.doubted, 2.0) << seed;
      } else if (!GetParam().slack) {
        EXPECT_EQ(score.doubted, 0.0) << seed;  // a push on the load is no lie of a cell
      }
      EXPECT_LE(score.error_max, GetParam().far) << seed;
      EXPECT_LE(score.error_end, 0.15) << seed;
      EXPECT_GE(score.separation_min, 0.8) << seed;
      EXPECT_LE(score.saturated_max, GetParam().slack ? 0.30 : real.late > 0 ? 0.10 : 0.05) << seed;
      EXPECT_NEAR(score.turn_deg, plan == &loop ? 360 : 0, GetParam().slack ? 10 : 5) << seed;  // it leans in a wind
    }
  }
}
INSTANTIATE_TEST_SUITE_P(Faults, FaultFlightTest, ::testing::ValuesIn(test::faults()),
                         [](const auto& info) { return std::string(info.param.name); });

}  // namespace
