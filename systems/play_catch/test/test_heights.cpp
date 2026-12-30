// How the aircraft find out which of them is higher than it says.

#include "play_catch/course.h"
#include "play_catch/sensors.h"

#include <gtest/gtest.h>

namespace {

using namespace play_catch;

const Setup kSetup = Setup::load(WORLD_FILE);

TEST(Heights, AreFoundFromHowTheySeeEachOther)
{
  double before = 0, after = 0;
  for (unsigned seed = 1; seed <= 20; ++seed) {
    const Effects effects{.noise = true, .seed = seed};
    Plant         plant(kSetup, effects);
    Sensors       sensors(plant, kSetup, effects);
    plant.reset(Vec3(5, 0, 1.3));
    slung_load::Random                 random(seed);
    const std::array<double, kAircraft> high{0.03 * random.normal(), 0.03 * random.normal(), 0.03 * random.normal()};
    const double                       middle = (high[0] + high[1] + high[2]) / kAircraft;
    Heights                            heights;
    for (int k = 0; k < 50; ++k) {
      for (int n = 0; n < 20; ++n) {
        plant.step({});  // they fall, all alike
      }
      std::array<UavState, kAircraft> said;
      for (int i = 0; i < kAircraft; ++i) {
        said[i] = plant.aircraft(i);
        said[i].position.z() += high[i];
      }
      if (const auto sights = sensors.sights()) {
        heights.see(plant.time(), said, *sights);
      }
    }
    for (int i = 0; i < kAircraft; ++i) {
      before += std::pow(high[i] - middle, 2) / 60;
      after += std::pow(high[i] - middle - heights.tooHigh()[i], 2) / 60;
    }
  }
  EXPECT_GT(std::sqrt(before), 0.02);
  EXPECT_LT(std::sqrt(after), 0.012);
}

TEST(Heights, WhatCannotBeIsNotBelieved)
{
  Heights                         heights;
  std::array<UavState, kAircraft> said{};
  for (int i = 0; i < kAircraft; ++i) {
    said[i].position = Setup::cornerDirection(i);
  }
  Sights sights{0.0, {}};
  sights.up[0][1] = std::nan("");
  heights.see(0.0, said, sights);
  sights.up[0][1] = 0.9;
  heights.see(0.0, said, sights);
  for (const double off : heights.tooHigh()) {
    EXPECT_EQ(off, 0.0);
  }
}

}  // namespace
