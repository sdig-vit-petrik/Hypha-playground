// The physics against closed forms.
#include "slung_load/formation_mpc.h"
#include "slung_load/plan.h"
#include "slung_load/plant.h"
#include "slung_load/sensors.h"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace slung_load;

struct PlantTest : ::testing::Test
{
  Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Plant   plant{vehicle, MODEL_FILE, {.drag = false}};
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
  const State wanted = FormationMpc::derivative(now, Input::Zero(), vehicle.still());
  plant.step(holding());
  const State then = plant.formation();
  const Vec3  acceleration = (part(then, at::velocity) - part(now, at::velocity)) / Plant::kStep;
  const Vec3  spin_up = (part(then, at::body_rate) - part(now, at::body_rate)) / Plant::kStep;
  EXPECT_LT((acceleration - part(wanted, at::velocity)).norm(), 0.02);
  EXPECT_LT((spin_up - part(wanted, at::body_rate)).norm(), 0.1);
}

// --- the effects, one at a time

TEST_F(PlantTest, ARotorTakesItsTime)
{
  Plant lagging(vehicle, MODEL_FILE, {.rotor_lag = true});
  lagging.reset(hover);
  const double before = lagging.rotorSpeeds(0)[0], wanted = vehicle.speedOf(20.0);
  std::array<Rotors, 4> thrusts{};
  thrusts[0].fill(20.0);
  for (int k = 0; k < 30; ++k) {
    lagging.step(thrusts);
  }
  EXPECT_NEAR((lagging.rotorSpeeds(0)[0] - before) / (wanted - before), 1 - std::exp(-1.0), 1e-3);
}

TEST_F(PlantTest, TheAirHoldsAMovingLoadBack)
{
  Plant airless(vehicle, MODEL_FILE, {.drag = false}), airy(vehicle, MODEL_FILE);
  State moving = hover;
  moving.segment<3>(at::velocity) = Vec3(6.8, 0, 0);
  for (Plant* one : {&airless, &airy}) {
    one->reset(moving);
    one->step(kNothing);
  }
  const Vec3 change = (airy.specificForce(0) - airless.specificForce(0)) * vehicle.load_mass;
  EXPECT_NEAR(change.x(), -0.5 * 1.225 * 0.10 * 6.8 * 6.8, 1e-3);
  EXPECT_NEAR(change.tail<2>().norm(), 0.0, 1e-3);
}

TEST_F(PlantTest, TheWindHasItsMeanAndItsTurbulence)
{
  double    along = 0, up = 0, squares = 0;
  const int seeds = 4, steps = 100000;  // 400 s in all, two hundred times as long as the turbulence is alike
  for (unsigned seed = 1; seed <= seeds; ++seed) {
    Plant windy(vehicle, MODEL_FILE, {.wind = true, .seed = seed});
    Vec3  sum = Vec3::Zero();
    for (int k = 0; k < steps; ++k) {
      if (k % 1000 == 0) {
        windy.reset(hover);
      }
      windy.step(kNothing);
      sum += windy.wind();
      up += windy.wind().z() / (seeds * steps);
      squares += windy.wind().z() * windy.wind().z() / (seeds * steps);
    }
    along += (sum / steps).head<2>().norm() / seeds;
  }
  EXPECT_NEAR(along, 2.0, 0.2);  // four standard errors
  EXPECT_NEAR(up, 0.0, 0.2);
  EXPECT_NEAR(std::sqrt(squares), 0.5, 0.05);
}

TEST_F(PlantTest, ASeedIsAFlightAndAnotherSeedAnother)
{
  const auto end = [&](unsigned seed) {
    Plant one(vehicle, MODEL_FILE, {.rotor_lag = true, .mismatch = true, .wind = true, .seed = seed});
    one.reset(hover);
    for (int k = 0; k < 200; ++k) {
      one.step(holding());
    }
    return one.formation();
  };
  plant.reset(hover);
  EXPECT_EQ(end(4), end(4));
  EXPECT_GT((end(4) - end(5)).norm(), 1e-3);
}

TEST_F(PlantTest, AMismatchStaysWithinItsBounds)
{
  double heaviest = 0, lightest = 10;
  for (unsigned seed = 1; seed <= 50; ++seed) {
    const Plant one(vehicle, MODEL_FILE, {.mismatch = true, .seed = seed});
    heaviest = std::max(heaviest, one.loadMass());
    lightest = std::min(lightest, one.loadMass());
    for (int i = 0; i < kUavs; ++i) {
      EXPECT_NEAR(one.thrustFactor(i), 1.0, 0.05);
    }
  }
  EXPECT_LE(heaviest, 1.05 * vehicle.load_mass);
  EXPECT_GE(lightest, 0.95 * vehicle.load_mass);
  EXPECT_GT(heaviest - lightest, 0.08 * vehicle.load_mass);
}

// --- the sensors

TEST_F(PlantTest, AnAccelerometerReadsGravityAtRestAndNothingInFreeFall)
{
  Sensors sensors(plant, vehicle, {});
  plant.reset(hover);
  for (int i = 0; i < kUavs; ++i) {  // held, before the first step
    EXPECT_LT((plant.uav(i).attitude * sensors.uavImu(i).accelerometer - Vec3(0, 0, 9.81)).norm(), 1e-9);
  }
  plant.step(holding());
  for (int i = 0; i < kUavs; ++i) {
    EXPECT_LT((plant.uav(i).attitude * sensors.uavImu(i).accelerometer - Vec3(0, 0, 9.81)).norm(), 0.02);
  }
  EXPECT_LT((sensors.loadImu().accelerometer - Vec3(0, 0, 9.81)).norm(), 0.02);

  State slack = hover;
  for (int i = 0; i < kUavs; ++i) {
    slack[at::tension(i)] = 0;
  }
  slack.segment<3>(at::position).z() += 0.1;  // each on its own: the cables hang
  plant.reset(slack);
  plant.step(kNothing);
  EXPECT_LT(sensors.loadImu().accelerometer.norm(), 0.02);
}

TEST_F(PlantTest, TheNoiseIsAsLargeAsTheFileSays)
{
  plant.reset(hover);
  Sensors exact(plant, vehicle, {}), noisy(plant, vehicle, {.noise = true, .seed = 2});
  const int count = 20000;
  Vec3      gyro = Vec3::Zero(), gyro_squares = Vec3::Zero(), place_squares = Vec3::Zero();
  double    range_squares = 0, tension_squares = 0;
  for (int k = 0; k < count; ++k) {
    const Vec3 rate = noisy.uavImu(1).gyro - exact.uavImu(1).gyro;
    gyro += rate / count;
    gyro_squares += rate.cwiseAbs2() / count;
    place_squares += (noisy.fix(1).position - exact.fix(1).position).cwiseAbs2() / count;
    range_squares += std::pow(noisy.range(1) - exact.range(1), 2) / count;
    tension_squares += std::pow(noisy.tension(1) - exact.tension(1), 2) / count;
  }
  EXPECT_GT(gyro.norm(), 1e-3);  // the bias
  EXPECT_LT(gyro.norm(), 0.03);
  for (int axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(std::sqrt(gyro_squares[axis] - gyro[axis] * gyro[axis]), vehicle.noise.gyro, 0.001);
    EXPECT_NEAR(std::sqrt(place_squares[axis]), vehicle.noise.position, 0.002);
  }
  EXPECT_NEAR(std::sqrt(range_squares), vehicle.noise.range, 0.003);
  EXPECT_NEAR(std::sqrt(tension_squares), vehicle.noise.tension, 0.01);
  EXPECT_NEAR(exact.range(1), vehicle.cable_length + hover[at::tension(1)] / vehicle.cable_stiffness, 1e-6);
}

// ------------------------------------------------------------------------------------------- pushes and gusts

TEST(PlantSpells, APushIsFeltByTheLoadWhileItLasts)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Effects       effects;
  effects.push = Spell{0.010, 0.020, Vec3(10, 0, 0)};
  Plant pushed(vehicle, MODEL_FILE, effects), left(vehicle, MODEL_FILE);
  pushed.reset(Plan::hover(vehicle, {0, 0, 5}).state(0));
  left.reset(Plan::hover(vehicle, {0, 0, 5}).state(0));
  for (int k = 0; k < 30; ++k) {
    const double before = part(pushed.formation(), at::velocity).x() - part(left.formation(), at::velocity).x();
    pushed.step({});
    left.step({});
    const double change = part(pushed.formation(), at::velocity).x() - part(left.formation(), at::velocity).x() - before;
    EXPECT_NEAR(change, k >= 10 && k < 20 ? 10 / vehicle.load_mass * Plant::kStep : 0.0, 3e-4) << k;
  }
}

TEST(PlantSpells, AKnockIsFeltByTheFirstAircraftAndALieIsOfItsCell)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Effects       effects;
  effects.knock = Spell{0.010, 0.020, Vec3(0, 12, 0)};
  effects.cell = Lie{0.010, 0.020, 0.5, 3.0};
  Plant plant(vehicle, MODEL_FILE, effects);
  plant.reset(Plan::hover(vehicle, {0, 0, 5}).state(0));
  Sensors sensors(plant, vehicle, effects);
  for (int k = 0; k < 30; ++k) {
    const bool lasts = k >= 10 && k < 20;
    EXPECT_NEAR(sensors.tension(0), lasts ? 0.5 * plant.tension(0) + 3 : plant.tension(0), 1e-9) << k;
    EXPECT_NEAR(sensors.tension(1), plant.tension(1), 1e-9) << k;
    const double before = plant.uav(0).velocity.y() + plant.uav(1).velocity.y();  // they hang alike, on either side
    plant.step({});
    EXPECT_NEAR(plant.uav(0).velocity.y() + plant.uav(1).velocity.y() - before, lasts ? 12 / vehicle.uav_mass * Plant::kStep : 0.0, 3e-4) << k;
  }
}

TEST(PlantSpells, AGustIsOnTopOfTheWindWhileItLasts)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Effects       effects;
  effects.gust = Spell{0.010, 0.020, Vec3(0, 5, 0)};
  Plant plant(vehicle, MODEL_FILE, effects);
  plant.reset(Plan::hover(vehicle, {0, 0, 5}).state(0));
  for (int k = 0; k < 30; ++k) {
    plant.step({});
    EXPECT_NEAR(plant.wind().y(), k >= 10 && k < 20 ? 5.0 : 0.0, 1e-9) << k;
  }
}

}  // namespace
