// The world of the game: the ball in the air, the net and what hangs on it, the kid's throws, the sensors.

#include "play_catch/kid.h"
#include "play_catch/sensors.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <set>

namespace {

using namespace play_catch;

const Setup kSetup = Setup::load(WORLD_FILE);

constexpr double kAway = 4.0;  // m from everything else

/// Holds the aircraft around the waiting place, by hand, the corners @p apart of the way out that the net allows: each pulls its
/// string with @p outward N.
std::array<Rotors, kAircraft> hover(const Plant& plant, double apart, double outward, double weight_share)
{
  std::array<Rotors, kAircraft> thrusts;
  const auto&                   v = kSetup.aircraft;
  for (int i = 0; i < kAircraft; ++i) {
    const UavState s = plant.aircraft(i);
    const Vec3     out = Setup::cornerDirection(i);
    const Vec3     place = kSetup.wait + (apart * kSetup.net.corner() + kSetup.net.string) * out - kSetup.hookOf(i);
    const Vec3     force = v.uav_mass * (40 * (place - s.position) - 10 * s.velocity + Vec3(0, 0, v.gravity)) + outward * out +
                       Vec3(0, 0, weight_share);
    const Vec3 up = s.attitude * Vec3::UnitZ(), axis = s.attitude.conjugate() * up.cross(force.normalized());
    const Vec3 pull = -outward * out - Vec3(0, 0, weight_share);  // it is tied below, so that turns the aircraft, too
    const Vec3 torque = v.uav_inertia.cwiseProduct(Vec3(400 * axis - 35 * s.rate)) - kSetup.hookOf(i).cross(s.attitude.conjugate() * pull);
    thrusts[i] = slung_load::allocate(v, force.dot(up), torque);
  }
  return thrusts;
}

TEST(World, AFreeBallFliesAsTheAirLetsIt)
{
  Plant        plant(kSetup);
  const Flight start{Vec3(5, kAway, 1.3), Vec3(-4.5, 0, 5.5)};
  plant.reset(start.position);
  plant.hold(start, Vec3::Zero());
  plant.step({});
  plant.release();
  const Flight released = plant.ball();
  const double from = plant.time();
  while (plant.time() < from + 1.0) {
    plant.step({});
  }
  Flight expected = released;
  expected.fly(kSetup, 1.0);
  EXPECT_LT((plant.ball().position - expected.position).norm(), 0.02);
  EXPECT_LT(expected.position.x(), released.position.x() - 3.0);
  EXPECT_GT(expected.position.x(), released.position.x() - 4.5 + 0.3) << "the air takes something off";
}

TEST(World, TheNetHangsBetweenTheAircraft)
{
  Plant plant(kSetup);
  plant.reset(Vec3(kAway, kAway, 0.05));
  const double share = kSetup.net.mass * 9.81 / 3;
  while (plant.time() < 6.0) {
    plant.step(hover(plant, 1.0, 1.0, share));
  }
  double lift = 0;
  for (int k = 0; k < 1000; ++k) {  // what the aircraft carry beside themselves, while the net swings a little
    plant.step(hover(plant, 1.0, 1.0, share));
    for (int i = 0; i < kAircraft; ++i) {
      lift += -kSetup.aircraft.uav_mass * 9.81 / 1000;
      for (const double speed : plant.rotorSpeeds(i)) {
        lift += kSetup.aircraft.thrustOf(speed) * (plant.aircraft(i).attitude * Vec3::UnitZ()).z() / 1000;
      }
    }
  }
  for (int i = 0; i < kAircraft; ++i) {
    const UavState s = plant.aircraft(i);
    EXPECT_LE((plant.corner(i) - s.position - s.attitude * kSetup.hookOf(i)).norm(), kSetup.net.string + 0.01);
    EXPECT_LT(s.velocity.norm(), 0.05);
  }
  EXPECT_NEAR(lift, kSetup.net.mass * 9.81, 0.03);
  for (const Vec3& point : plant.net()) {
    EXPECT_LT(point.z(), kSetup.wait.z() + 0.05);
    EXPECT_GT(point.z(), kSetup.wait.z() - 0.45);
  }
  EXPECT_FALSE(plant.touching().aircraft);
}

/// The momentum of the wash through a plane below an aircraft is the thrust that made it, however far below.
TEST(World, TheWashCarriesTheThrust)
{
  Plant plant(kSetup);
  plant.reset(Vec3(kAway, kAway, 0.05));
  while (plant.time() < 0.5) {
    plant.step(hover(plant, 1.0, 0.0, kSetup.net.mass * 9.81 / 3));
  }
  const UavState s = plant.aircraft(0);
  double         thrust = 0;
  for (const double speed : plant.rotorSpeeds(0)) {
    thrust += kSetup.aircraft.thrustOf(speed);
  }
  for (const double below : {0.2, 1.0}) {
    double           momentum = 0;
    constexpr double kCell = 0.01;
    for (double x = -0.6; x <= 0.6; x += kCell) {
      for (double y = -0.6; y <= 0.6; y += kCell) {
        const Vec3 air = plant.air(s.position + s.attitude * Vec3(x, y, -below));
        momentum += kSetup.aircraft.air_density * air.squaredNorm() * kCell * kCell;
      }
    }
    EXPECT_NEAR(momentum, thrust, 0.03 * thrust) << below;
  }
  EXPECT_EQ(plant.air(s.position + s.attitude * Vec3(0, 0, 0.1)).norm(), 0.0) << "above it";
}

TEST(World, TheWashPushesTheBallDown)
{
  Plant plant(kSetup);
  plant.reset(Vec3(kAway, kAway, 0.05));
  const auto hovering = [&] { return hover(plant, 1.0, 0.0, kSetup.net.mass * 9.81 / 3); };
  while (plant.time() < 0.5) {
    plant.step(hovering());
  }
  const Vec3 below = plant.aircraft(0).position - Vec3(0, 0, 0.4);
  plant.hold({below, Vec3::Zero()}, Vec3::Zero());
  plant.step(hovering());
  plant.release();
  for (int k = 0; k < 200; ++k) {
    plant.step(hovering());
  }
  EXPECT_LT(plant.ball().velocity.z(), -9.81 * 0.2 - 0.3);
}

/// In a draught the aircraft have to hold what the air does to the net and to themselves.
TEST(World, TheAirDragsAtTheNet)
{
  play_catch::Setup windy = kSetup;
  windy.wind = 8.0;
  Plant plant(windy, Effects{.wind = true, .seed = 5});
  plant.reset(Vec3(kAway, kAway, 0.05));
  const Vec3 wind = plant.air(Vec3(50, 50, 1));
  ASSERT_GT(wind.norm(), 1.5);
  EXPECT_LE(wind.norm(), 8.0);
  const double share = kSetup.net.mass * 9.81 / 3;
  while (plant.time() < 4.0) {
    plant.step(hover(plant, 1.0, 1.0, share));
  }
  double held = 0;
  for (int k = 0; k < 2000; ++k) {
    plant.step(hover(plant, 1.0, 1.0, share));
    for (int i = 0; i < kAircraft; ++i) {
      for (const double speed : plant.rotorSpeeds(i)) {
        held -= kSetup.aircraft.thrustOf(speed) * (plant.aircraft(i).attitude * Vec3::UnitZ()).dot(wind.normalized()) / 2000;
      }
    }
  }
  const double area = kSetup.net.drag_area + 3 * kSetup.aircraft.uav_area;
  const double expected = 0.5 * kSetup.aircraft.air_density * area * wind.squaredNorm();
  EXPECT_NEAR(held, expected, 0.15 * expected);
}

/// Stretched flat it would let the ball roll over its edge; let loose it hangs around it.
TEST(World, ADroppedBallStaysInALooseNet)
{
  Plant plant(kSetup);
  plant.reset(kSetup.wait + Vec3(0.1, 0.05, 1.0));
  const double share = (kSetup.net.mass + kSetup.ball.mass) * 9.81 / 3;
  while (plant.time() < 4.0) {
    plant.step(hover(plant, 0.8, 0.3, share));
  }
  EXPECT_TRUE(plant.touching().ball_net);
  EXPECT_LT(plant.ball().velocity.norm(), 0.3);
  EXPECT_LT((plant.ball().position - kSetup.wait).norm(), 0.6);
}

TEST(World, ThrowsAreWithinWhatWasAgreed)
{
  Kid              kid(kSetup, 1);
  std::set<double> different;
  double           farthest = 0, longest = 0, shortest = 9;
  for (int k = 0; k < 200; ++k) {
    const Kid::Throw t = kid.draw(true);
    Flight           flight = t.release;
    flight.fly(kSetup, t.flight);
    EXPECT_LT((flight.position - t.aim).norm(), 0.01);
    EXPECT_LT(flight.velocity.z(), 0) << "on its way down";
    const double far = (flight.position - kSetup.wait).head<2>().norm();
    EXPECT_LE(far, 0.81);
    EXPECT_LE((t.release.position - Vec3(5, 0, 1.3)).cwiseAbs().maxCoeff(), 0.15);
    farthest = std::max(farthest, far);
    longest = std::max(longest, t.flight);
    shortest = std::min(shortest, t.flight);
    different.insert(t.aim.x());
  }
  EXPECT_EQ(different.size(), 200);
  EXPECT_GT(farthest, 0.75);
  EXPECT_GT(longest, 1.18);
  EXPECT_LE(longest, 1.2);
  EXPECT_LT(shortest, 0.97);
  EXPECT_GE(shortest, 0.95);
  EXPECT_GT((kid.draw(false).aim - kSetup.wait).norm(), 1.5);
}

/// Without aircraft the ball falls to the ground, and the kid is given it back.
TEST(World, TheKidThrowsAgainAndAgain)
{
  Plant plant(kSetup);
  Kid   kid(kSetup, 3);
  plant.reset(Vec3(5, 0, 1.3));
  while (plant.time() < 20.0 && kid.scores().size() < 3) {
    kid.act(plant);
    plant.step({});
    kid.judge(plant);
  }
  ASSERT_EQ(kid.scores().size(), 3);
  for (const Score& score : kid.scores()) {
    EXPECT_FALSE(score.caught);
    EXPECT_FALSE(score.returned);
  }
  EXPECT_GT(kid.scores()[1].time, kid.scores()[0].time + 1.0);
}

TEST(World, DistancesAreLateNoisyAndOff)
{
  const Effects effects{.noise = true, .seed = 7};
  Plant         plant(kSetup, effects);
  Sensors       sensors(plant, kSetup, effects);
  const Vec3    ball(3, kAway, 0.05);
  plant.reset(ball);
  std::array<double, kStations> sum{}, squares{};
  int                           count = 0;
  for (int k = 0; k < 4000; ++k) {
    if (k % 2 == 0) {  // more often than in the game, to have many
      if (const auto sample = sensors.ranges()) {
        EXPECT_NEAR(plant.time() - sample->time, kSetup.late, 1e-6);
        ++count;
        for (int s = 0; s < kStations; ++s) {
          const double off = sample->ranges[s] - (ball - kSetup.stations[s]).norm();
          sum[s] += off;
          squares[s] += off * off;
        }
      } else {
        EXPECT_LT(plant.time(), kSetup.late);
      }
    }
    plant.hold({ball, Vec3::Zero()}, Vec3::Zero());
    plant.step({});
  }
  double bias = 0;
  for (int s = 0; s < kStations; ++s) {
    const double mean = sum[s] / count;
    EXPECT_NEAR(std::sqrt(squares[s] / count - mean * mean), 0.10, 0.01);
    bias += mean * mean / kStations;
  }
  EXPECT_GT(std::sqrt(bias), 0.03);
  EXPECT_LT(std::sqrt(bias), 0.25);
}

TEST(World, TheBallFeelsWhenItIsThrown)
{
  Plant   plant(kSetup);
  Kid     kid(kSetup, 1);
  Sensors sensors(plant, kSetup, {});
  plant.reset(Vec3(5, 0, 1.3));
  double swinging = 0, flying = 0, held = 0;
  bool   before = true;
  while (plant.time() < 4.0 && kid.scores().empty()) {
    kid.act(plant);
    plant.step({});
    if (plant.time() < 0.9) {
      held = sensors.ballPush();
    } else if (kid.hasBall()) {
      swinging = std::max(swinging, sensors.ballPush());
    } else if (!before) {
      flying = sensors.ballPush();
      break;
    }
    before = kid.hasBall();
  }
  EXPECT_NEAR(held, 9.81, 0.01);
  EXPECT_GT(swinging, 25);
  EXPECT_LT(flying, 5);
}

TEST(World, ASeedIsAWorld)
{
  const auto play = [](unsigned seed) {
    const Effects effects{.rotor_lag = true, .noise = true, .mismatch = true, .seed = seed};
    Plant         plant(kSetup, effects);
    Kid           kid(kSetup, seed);
    Sensors       sensors(plant, kSetup, effects);
    plant.reset(Vec3(5, 0, 1.3));
    double sum = 0;
    while (plant.time() < 2.0) {
      kid.act(plant);
      plant.step({});
      sum += sensors.imu(1).accelerometer.x() + plant.ball().position.x();
    }
    return sum;
  };
  EXPECT_EQ(play(1), play(1));
  EXPECT_NE(play(1), play(2));
}

}  // namespace
