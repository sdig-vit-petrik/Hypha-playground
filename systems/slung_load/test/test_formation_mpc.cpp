// The solver in C against the one in Python (golden_solve.csv, written by slung_load.export), and what it does with
// inputs that are not sound.
#include "slung_load/formation_mpc.h"
#include "slung_load/plan.h"
#include "support.h"

#include <gtest/gtest.h>

#include <limits>

namespace {

using namespace slung_load;

FormationMpc::Knots along(const Plan& plan, double start)
{
  FormationMpc::Knots knots;
  for (int k = 0; k <= FormationMpc::kSteps; ++k) {
    knots.x[k] = plan.state(start + k * FormationMpc::kStep);
    if (k < FormationMpc::kSteps) {
      knots.u[k] = plan.input(start + k * FormationMpc::kStep);
    }
  }
  return knots;
}

struct FormationMpcTest : ::testing::Test
{
  Vehicle      vehicle = Vehicle::load(VEHICLE_FILE);
  Plan         loop = Plan::load(LOOP_PLAN);
  FormationMpc mpc;

  State beside() const
  {
    State x = loop.state(0.0);
    x.head<3>() += Vec3(0.096, 0.12, 0.128);
    return x;
  }
};

TEST_F(FormationMpcTest, TheSolverWasGeneratedForThisVehicle)
{
  const State hover = Plan::hover(vehicle, {0, 0, 5}).state(0.0);
  EXPECT_LT(FormationMpc::derivative(hover, Input::Zero(), vehicle.still()).cwiseAbs().maxCoeff(), 1e-9);
  State moving = hover;
  moving.segment<3>(at::velocity) = Vec3(5, -2, 1);
  const Outside outside{2.2, Vec3(1, 2, 0)};
  const Vec3    force = vehicle.drag(vehicle.load_area, Vec3(5, -2, 1), outside.wind);
  Vec3          pull = Vec3::Zero();
  for (int i = 0; i < kUavs; ++i) {
    pull -= hover[at::tension(i)] * part(hover, at::cable(i));
  }
  const Vec3 wanted = (force + pull) / outside.load_mass - Vec3(0, 0, vehicle.gravity);
  EXPECT_LT((part(FormationMpc::derivative(moving, Input::Zero(), outside), at::velocity) - wanted).norm(), 1e-6);
}

TEST_F(FormationMpcTest, AHoverStaysAHover)
{
  const Plan  hover = Plan::hover(vehicle, {1, 2, 5});
  const auto& solution = mpc.solve(hover.state(0.0), along(hover, 0.0), vehicle.still());
  ASSERT_TRUE(solution.ok);
  EXPECT_LT(solution.knots.u[0].cwiseAbs().maxCoeff(), 1e-3);
  EXPECT_LT((solution.knots.x[40] - hover.state(0.0)).cwiseAbs().maxCoeff(), 1e-4);
}

TEST_F(FormationMpcTest, ItAnswersAsThePythonOneDoes)
{
  const auto golden = test::readCsv(GOLDEN_SOLVE);
  ASSERT_EQ(golden.size(), 8U);
  size_t line = 0;
  for (const Outside& outside : {vehicle.still(), Outside{2.1, Vec3(3.0, -1.0, 0.5)}}) {
    mpc.reset();
    const auto& solution = mpc.solve(beside(), along(loop, 0.0), outside);
    ASSERT_TRUE(solution.ok);
    for (int knot = 0; knot < FormationMpc::kSteps; knot += 13, ++line) {
      for (int i = 0; i < kStates; ++i) {
        EXPECT_NEAR(solution.knots.x[knot][i], golden[line][i], 1e-5) << "knot " << knot << " state " << i;
      }
      for (int i = 0; i < kInputs; ++i) {
        EXPECT_NEAR(solution.knots.u[knot][i], golden[line][kStates + i], 1e-3) << "knot " << knot << " input " << i;
      }
    }
  }
}

TEST_F(FormationMpcTest, BothSignsOfAnAttitudeAreTheSame)
{
  const auto x = mpc.solve(beside(), along(loop, 0.0), vehicle.still()).knots.x[20];
  mpc.reset();
  State other = beside();
  other.segment<4>(at::attitude) *= -1;
  const auto& solution = mpc.solve(other, along(loop, 0.0), vehicle.still());
  ASSERT_TRUE(solution.ok);
  EXPECT_LT((solution.knots.x[20].head<3>() - x.head<3>()).norm(), 1e-6);
  EXPECT_NEAR(std::abs(attitude(solution.knots.x[20]).normalized().dot(attitude(x).normalized())), 1.0, 1e-9);
}

TEST_F(FormationMpcTest, AnInputThatIsNotFiniteIsRefusedAndTheNextSolveIsSound)
{
  const auto reference = along(loop, 0.0);
  State      broken = beside();
  broken[at::tension(2)] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(mpc.solve(broken, reference, vehicle.still()).ok);
  EXPECT_TRUE(mpc.solve(beside(), reference, vehicle.still()).ok);
}

TEST_F(FormationMpcTest, ASlackCableIsSolved)
{
  State slack = beside();
  slack[at::tension(1)] = 0.0;
  const auto& solution = mpc.solve(slack, along(loop, 0.0), vehicle.still());
  ASSERT_TRUE(solution.ok);
  EXPECT_GT(solution.knots.x[10][at::tension(1)], 2.0);
}

TEST_F(FormationMpcTest, ShiftedByTwoStepsItGoesOnWhereItWillBe)
{
  mpc.solve(loop.state(3.0), along(loop, 3.0), vehicle.still());
  mpc.shift(2);
  const auto& solution = mpc.solve(loop.state(3.1), along(loop, 3.1), vehicle.still());
  ASSERT_TRUE(solution.ok);
  for (int k : {0, 10, 30}) {
    EXPECT_LT((solution.knots.x[k].head<3>() - loop.state(3.1 + k * 0.05).head<3>()).norm(), 0.01) << k;
  }
}

TEST_F(FormationMpcTest, TheModelMovesAsThePlanDoes)
{
  // 1e-3 is what the plan itself is checked with
  for (double t = 0; t < loop.duration(); t += 0.5) {
    const State x = FormationMpc::advance(loop.state(t), loop.input(t), 0.05, vehicle.still());
    EXPECT_LT((x - loop.state(t + 0.05)).cwiseAbs().maxCoeff(), 2e-3) << t;
  }
}

}  // namespace
