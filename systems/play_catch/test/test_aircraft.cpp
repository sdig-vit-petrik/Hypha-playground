// The aircraft with the net between them, along paths that somebody else has made.

#include "crew.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>

namespace {

using namespace play_catch;

const Setup kSetup = Setup::load(WORLD_FILE);
const Gains kGains = Gains::load(FLIGHT_FILE);

constexpr Effects kAll{.rotor_lag = true, .noise = true, .mismatch = true, .seed = 1};

const Pose kWaiting{kSetup.wait, Vec2::Zero(), 0.94 * tautRadius(kSetup)};

double off(const Crew& crew, const Pose& pose)
{
  double most = 0;
  for (int i = 0; i < kAircraft; ++i) {
    most = std::max(most, (crew.plant.aircraft(i).position - placeOf(kSetup, pose, i)).norm());
  }
  return most;
}

/// Flies @p course until @p end.
void fly(Crew& crew, const Course& course, double end)
{
  crew.fly(kSetup, course);
  while (crew.plant.time() < end) {
    crew.step();
    ASSERT_FALSE(crew.plant.touching().aircraft) << crew.plant.time();
  }
}

TEST(Course, IsWhereItIsToBeInTime)
{
  const Motion from{kWaiting, Pose{{1, 0, 0}, {0, 0}, 0}, Pose{{0, 2, 0}, {0, 0}, 0}};
  Pose         there = kWaiting;
  there.middle += Vec3(0.5, -0.3, 0.1);
  Course course(1.0, from);
  course.reach(there, 0.6).to({kWaiting, {}, {}}, 0.8);
  EXPECT_NEAR((course.at(1.0).pose.middle - kWaiting.middle).norm(), 0, 1e-9);
  EXPECT_NEAR((course.at(1.6).pose.middle - there.middle).norm(), 0, 1e-9);
  EXPECT_NEAR((course.at(2.4).pose.middle - kWaiting.middle).norm(), 0, 1e-9);
  for (double t = 1.01; t < 2.39; t += 0.02) {  // the velocity is the slope of the place, and the acceleration of the velocity
    const Motion before = course.at(t - 1e-5), here = course.at(t), after = course.at(t + 1e-5);
    EXPECT_LT(((after.pose.middle - before.pose.middle) / 2e-5 - here.velocity.middle).norm(), 1e-3);
    EXPECT_LT(((after.velocity.middle - before.velocity.middle) / 2e-5 - here.acceleration.middle).norm(), 0.05);
  }
}

TEST(Aircraft, HoldTheNetStill)
{
  for (const Effects& effects : {Effects{}, kAll}) {
    Crew crew(kSetup, kGains, effects);
    crew.plant.reset(Vec3(5, 0, 0.05));
    fly(crew, Course(0.0, {kWaiting, {}, {}}), 5.0);
    EXPECT_LT(off(crew, kWaiting), effects.noise ? 0.12 : 0.03);
    for (int i = 0; i < kAircraft; ++i) {
      EXPECT_LT(crew.plant.aircraft(i).velocity.norm(), 0.15);
    }
  }
}

/// As for a throw that comes down at the edge of what they can reach.
TEST(Aircraft, AreWhereTheBallComesDownInTime)
{
  constexpr double kFrom = 3.0, kFor = 0.65;
  for (const Vec3& aside : {Vec3(0, 0.8, 0), Vec3(-0.8, 0, 0), Vec3(0.8, 0, 0)}) {
    Pose there = kWaiting;
    there.middle += aside;
    Course course(kFrom, {kWaiting, {}, {}});
    Pose closed = kWaiting;  // it stops as the planner does: taut, the net would billow up into the rotors
    closed.radius = 0.745 * tautRadius(kSetup);
    course.reach(there, kFor).rest(0.72, closed);
    Crew crew(kSetup, kGains, kAll);
    crew.plant.reset(Vec3(5, 0, 0.05));
    fly(crew, course, kFrom + kFor);
    EXPECT_LT(off(crew, there), 0.12);
    fly(crew, course, kFrom + 2.0);
    EXPECT_LT(off(crew, course.at(kFrom + 2.0).pose), 0.15);
  }
}

/// A path that is sent anew all the time is the same path.
TEST(Aircraft, FlyTheSameHoweverOftenTheyAreTold)
{
  Pose there = kWaiting;
  there.middle += Vec3(0, 0.8, 0);
  Course course(1.0, {kWaiting, {}, {}});
  course.reach(there, 0.6).rest(0.6, kWaiting);
  std::array<Crew, 2> crews{Crew(kSetup, kGains, Effects{}), Crew(kSetup, kGains, Effects{})};
  for (Crew& crew : crews) {
    crew.plant.reset(Vec3(5, 0, 0.05));
    crew.fly(kSetup, course);
  }
  double most = 0;
  for (int k = 1; k < 2500; ++k) {
    if (k % 20 == 0) {
      crews[1].fly(kSetup, course);
    }
    for (Crew& crew : crews) {
      crew.step();
    }
    most = std::max(most, (crews[0].plant.aircraft(1).position - crews[1].plant.aircraft(1).position).norm());
  }
  EXPECT_LT(most, 0.01);
}

TEST(Aircraft, StayWithoutAPath)
{
  AircraftController controller(kSetup, kGains, 0);
  EXPECT_FALSE(controller.step(0.0, {}, {}));
}

}  // namespace
