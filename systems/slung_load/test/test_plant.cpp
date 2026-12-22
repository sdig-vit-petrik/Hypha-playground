// The physics against closed forms.
#include "slung_load/formation_mpc.h"
#include "slung_load/plan.h"
#include "slung_load/plant.h"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace slung_load;

struct PlantTest : ::testing::Test
{
  Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Plant   plant{vehicle, MODEL_FILE};
  State   hover = Plan::hover(vehicle, {0, 0, 5}).state(0);

  static constexpr std::array<Rotors, 4> kNothing{};

  /// What holds each aircraft at rest: its weight and its cable, and the torque of the cable at the hook.
  std::array<Rotors, 4> holding() const
  {
    std::array<Rotors, 4> result;
    for (int i = 0; i < kUavs; ++i) {
      const UavState uav = plant.uav(i);
      const Vec3     pull = plant.tension(i) * plant.formation().segment<3>(at::cable(i));
      const Vec3     up = uav.attitude * Vec3::UnitZ();
      const Vec3     force = Vec3(0, 0, vehicle.uav_mass * vehicle.gravity) - pull;
      result[i] = allocate(vehicle, force.dot(up), -vehicle.uav_hook.cross(uav.attitude.conjugate() * pull));
    }
    return result;
  }
  Vec3 centreOfAll() const
  {
    Vec3 sum = vehicle.load_mass * plant.formation().head<3>();
    for (int i = 0; i < kUavs; ++i) {
      sum += vehicle.uav_mass * plant.uav(i).position;
    }
    return sum / (vehicle.load_mass + 4 * vehicle.uav_mass);
  }
};

TEST_F(PlantTest, ItStartsInTheStateItIsGiven)
{
  plant.reset(hover);
  EXPECT_LT((plant.formation() - hover).cwiseAbs().maxCoeff(), 1e-9);
}

TEST_F(PlantTest, AFormationThatIsHeldStays)
{
  plant.reset(hover);
  for (int k = 0; k < 100; ++k) {
    plant.step(holding());
  }
  EXPECT_LT((plant.formation() - hover).head<3>().norm(), 1e-3);
  EXPECT_LT((plant.formation() - hover).cwiseAbs().maxCoeff(), 2e-2);
}

TEST_F(PlantTest, CablesPushNothingAsAWhole)
{
  // whatever the cables do between the bodies, the centre of all mass falls freely.
  plant.reset(hover);
  const Vec3 start = centreOfAll();
  double     least = 1e9, most = 0;
  for (int k = 0; k < 500; ++k) {
    plant.step(kNothing);
    least = std::min(least, plant.tension(0));
    most = std::max(most, plant.tension(0));
  }
  const Vec3 fallen = centreOfAll() - start;
  EXPECT_NEAR(fallen.z(), -vehicle.gravity * 0.5 * 0.5 / 2, 0.005);
  EXPECT_LT(fallen.head<2>().norm(), 1e-9);
  EXPECT_GE(least, 0.0);
  EXPECT_GT(most, 1.0);
}

TEST_F(PlantTest, ASlackCableDoesNotPull)
{
  State falling = hover;
  falling[at::velocity + 2] = 1.0;  // the load goes up towards the aircraft
  plant.reset(falling);
  for (int k = 0; k < 50; ++k) {
    plant.step(kNothing);
  }
  for (int i = 0; i < kUavs; ++i) {
    EXPECT_EQ(plant.tension(i), 0.0) << i;
  }
}

TEST_F(PlantTest, ATorqueTurnsAnAircraftAsItsInertiaSays)
{
  State apart = hover;
  apart[at::velocity + 2] = 3.0;  // slack from the second step on
  plant.reset(apart);
  std::array<Rotors, 4> thrusts{};
  thrusts[2] = allocate(vehicle, 40.0, {0.5, 0, 0});
  const Vec3 before = plant.uav(2).rate;
  for (int k = 0; k < 20; ++k) {
    plant.step(thrusts);
  }
  // the cable's first pull turns it a little; it is the same without the torque
  Plant other(vehicle, MODEL_FILE);
  other.reset(apart);
  thrusts[2] = allocate(vehicle, 40.0, Vec3::Zero());
  for (int k = 0; k < 20; ++k) {
    other.step(thrusts);
  }
  EXPECT_NEAR((plant.uav(2).rate - other.uav(2).rate).x(), 0.5 / vehicle.uav_inertia.x() * 0.02, 3e-3);
  EXPECT_LT(before.norm(), 1e-9);
}

TEST_F(PlantTest, TheModelOfTheMpcAndThePhysicsPullTheLoadAlike)
{
  // the load, thrown and turning: its acceleration by MuJoCo against the one of the solver's model
  State thrown = hover;
  thrown.segment<3>(at::velocity) = Vec3(0.3, -0.2, 0.0);
  thrown.segment<3>(at::body_rate) = Vec3(0.8, 0.5, -1.0);
  thrown.segment<4>(at::attitude) = Eigen::Vector4d(0.98, 0.1, -0.15, 0.05).normalized();
  plant.reset(thrown);
  const State now = plant.formation();
  const State wanted = FormationMpc::derivative(now, Input::Zero());
  plant.step(holding());
  const State then = plant.formation();
  const Vec3  acceleration = (part(then, at::velocity) - part(now, at::velocity)) / Plant::kStep;
  const Vec3  spin_up = (part(then, at::body_rate) - part(now, at::body_rate)) / Plant::kStep;
  EXPECT_LT((acceleration - part(wanted, at::velocity)).norm(), 0.02);
  EXPECT_LT((spin_up - part(wanted, at::body_rate)).norm(), 0.1);
}

}  // namespace
