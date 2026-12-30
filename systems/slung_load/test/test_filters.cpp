// The filters against the truth of a flight that does not listen to them.
#include "flight.h"

#include <gtest/gtest.h>

#include <limits>

namespace {

using namespace slung_load;

constexpr double kDegree = std::numbers::pi / 180;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

double turn(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b)
{
  return a.angularDistance(b);
}

struct Rms
{
  double sum{0}, most{0};
  long   count{0};
  void   add(double value)
  {
    sum += value * value;
    most = std::max(most, std::abs(value));
    ++count;
  }
  double value() const
  {
    return std::sqrt(sum / count);
  }
};

struct FiltersTest : ::testing::Test
{
  Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Plan    loop = Plan::load(LOOP_PLAN);
  Effects noisy{.noise = true, .seed = 1};
};

// ------------------------------------------------------------------------------------------- an aircraft

TEST_F(FiltersTest, AnAircraftKnowsWhereItIsAllAroundTheLoop)
{
  UavFilter              filter(vehicle);
  std::optional<Sensors> sensors;
  Rms                    position, velocity, tilt, normalized;
  long                   k = 0;
  test::fly(vehicle, loop, {.effects = noisy, .watch = [&](double now, const Plant& plant) {
    if (!sensors) {
      sensors.emplace(plant, vehicle, noisy);
    }
    if (k % 2 == 0) {
      filter.imu(now, sensors->uavImu(1));
    }
    if (k % 20 == 0) {
      filter.fix(now, sensors->fix(1));
    }
    if (const auto state = filter.state(); state && k % 2 == 0 && now > 2.0) {
      const UavState truth = plant.uav(1);
      position.add((state->position - truth.position).norm());
      velocity.add((state->velocity - truth.velocity).norm());
      tilt.add(turn(state->attitude, truth.attitude));
      const auto&           estimate = filter.estimate();
      const UavFilter::Estimate real{truth.position, truth.velocity, truth.attitude, estimate.x.gyro_bias, estimate.x.accelerometer_bias};
      const Eigen::Matrix<double, 9, 1> error = real.from(estimate.x).head<9>();
      normalized.add(std::sqrt(error.dot(estimate.p.topLeftCorner<9, 9>().ldlt().solve(error)) / 9));
    }
    ++k;
  }});
  std::printf("aircraft: %.1f cm (%.1f), %.1f cm/s (%.1f), %.2f deg (%.2f); normalized %.2f\n", 100 * position.value(),
              100 * position.most, 100 * velocity.value(), 100 * velocity.most, tilt.value() / kDegree, tilt.most / kDegree,
              normalized.value());
  ASSERT_GT(position.count, 5000);
  EXPECT_LT(position.value(), 0.02);
  EXPECT_LT(velocity.value(), 0.05);
  EXPECT_LT(tilt.value(), 1.0 * kDegree);
  // it knows how good it is: neither much worse than it says nor much better
  EXPECT_GT(normalized.value(), 0.5);
  EXPECT_LT(normalized.value(), 1.5);
}

/// An aircraft that stands still, tilted, with perfect sensors.
struct Still
{
  Eigen::Quaterniond attitude{Eigen::AngleAxisd(0.4, Vec3(1, 2, 0).normalized())};
  Vec3               position{1, 2, 3};

  Imu imu() const
  {
    return {Vec3::Zero(), attitude.conjugate() * Vec3(0, 0, 9.81)};
  }
  Fix fix() const
  {
    const Vec3 nose = attitude * Vec3::UnitX();
    return {position, Vec3::Zero(), std::atan2(nose.y(), nose.x())};
  }
};

TEST_F(FiltersTest, NothingIsKnownBeforeAFix)
{
  UavFilter filter(vehicle);
  filter.imu(0.0, Still{}.imu());
  EXPECT_FALSE(filter.state());
  filter.fix(0.0, Still{}.fix());
  ASSERT_TRUE(filter.state());
  EXPECT_LT(turn(filter.state()->attitude, Still{}.attitude), 0.1 * kDegree);
  EXPECT_LT((filter.state()->position - Still{}.position).norm(), 1e-6);
}

TEST_F(FiltersTest, ASecondWithoutAFixIsBridged)
{
  const Still still;
  UavFilter   filter(vehicle);
  Random      random(1);
  for (int k = 0; k < 3000; ++k) {
    const double time = 1.79e9 + 0.002 * k;
    Imu          sample = still.imu();
    sample.gyro += Vec3(0.005, -0.005, 0.005) + vehicle.noise.gyro * random.normal3();
    sample.accelerometer += Vec3(0.05, 0.05, -0.05) + vehicle.noise.accelerometer * random.normal3();
    filter.imu(time, sample);
    if (k % 10 == 0 && k < 2500) {
      filter.fix(time, still.fix());
    }
  }
  ASSERT_TRUE(filter.state());
  EXPECT_LT((filter.state()->position - still.position).norm(), 0.3);
}

TEST_F(FiltersTest, ASampleThatIsNotSoundIsLeftOut)
{
  const Still still;
  UavFilter   filter(vehicle);
  for (int k = 0; k < 100; ++k) {
    const double time = 0.002 * k;
    filter.imu(time, still.imu());
    filter.imu(time, still.imu());                                          // again
    filter.imu(time - 0.01, {Vec3::Ones(), Vec3::Ones()});                   // late
    filter.imu(time + 0.001, {Vec3(kNan, 0, 0), still.imu().accelerometer});
    filter.fix(time, {Vec3(0, kNan, 0), Vec3::Zero(), 0.0});
    filter.fix(kNan, still.fix());
    filter.fix(time, still.fix());
    ASSERT_TRUE(filter.state()) << k;
    ASSERT_LT((filter.state()->position - still.position).norm(), 1e-3) << k;
    ASSERT_LT(turn(filter.state()->attitude, still.attitude), 0.1 * kDegree) << k;
  }
}

TEST_F(FiltersTest, AfterAGapOfTheImuItStartsAgainWithAFix)
{
  Still     still;
  UavFilter filter(vehicle);
  filter.imu(0.0, still.imu());
  filter.fix(0.0, still.fix());
  still.position = {5, 5, 5};
  filter.imu(3.0, still.imu());
  EXPECT_FALSE(filter.state());
  filter.fix(3.0, still.fix());
  ASSERT_TRUE(filter.state());
  EXPECT_LT((filter.state()->position - still.position).norm(), 1e-6);
}

// ------------------------------------------------------------------------------------------- the load

struct LoadTest : FiltersTest, ::testing::WithParamInterface<unsigned>
{
};

TEST_P(LoadTest, TheLoadIsKnownAllAroundTheLoop)
{
  const Effects          all{.rotor_lag = true, .noise = true, .mismatch = true, .wind = true, .seed = GetParam()};
  std::optional<test::Onboard> onboard;
  Rms                    position, velocity, tilt, rate, cable, wind, normalized;
  double                 mass_at_start = 0;
  test::fly(vehicle, loop, {.effects = all, .told = true, .hold = 3.0, .watch = [&](double now, const Plant& plant) {
    if (!onboard) {
      onboard.emplace(plant, vehicle, all);
    }
    onboard->step(now);
    const auto& estimate = onboard->load.estimate();
    if (now < 0) {
      mass_at_start = estimate.x.mass / plant.loadMass();
    }
    if (const auto got = onboard->load.formation(); got && onboard->k % 2 == 1 && now > 0) {
      const State truth = plant.formation();
      position.add((part(*got, at::position) - part(truth, at::position)).norm());
      velocity.add((part(*got, at::velocity) - part(truth, at::velocity)).norm());
      tilt.add(turn(attitude(*got), attitude(truth)));
      rate.add((part(*got, at::body_rate) - part(truth, at::body_rate)).norm());
      for (int i = 0; i < 4; ++i) {
        cable.add((part(*got, at::cable(i)) - part(truth, at::cable(i))).norm());
      }
      if (now > 5 && now < 8) {
        wind.add((estimate.x.wind - plant.wind()).norm());
      }
      LoadFilter::Estimate real = estimate.x;
      real.position = part(truth, at::position);
      real.velocity = part(truth, at::velocity);
      real.attitude = attitude(truth);
      const Eigen::Matrix<double, 9, 1> error = real.from(estimate.x).head<9>();
      normalized.add(std::sqrt(error.dot(estimate.p.topLeftCorner<9, 9>().ldlt().solve(error)) / 9));
    }
  }});
  std::printf("load: %.1f cm (%.1f), %.1f cm/s (%.1f), %.2f deg (%.2f), %.3f rad/s (%.3f), cables %.2f deg (%.2f), "
              "mass %.2f %% off at the start, wind %.1f m/s (%.1f); normalized %.2f\n",
              100 * position.value(), 100 * position.most, 100 * velocity.value(), 100 * velocity.most, tilt.value() / kDegree,
              tilt.most / kDegree, rate.value(), rate.most, cable.value() / kDegree, cable.most / kDegree,
              100 * (mass_at_start - 1), wind.value(), wind.most, normalized.value());
  ASSERT_GT(position.count, 7000);
  EXPECT_LT(position.value(), 0.04);
  EXPECT_LT(velocity.value(), 0.10);
  EXPECT_LT(tilt.value(), 2.0 * kDegree);
  EXPECT_LT(cable.value(), 1.0 * kDegree);
  EXPECT_NEAR(mass_at_start, 1.0, 0.015);
  EXPECT_LT(wind.value(), 1.0);
  EXPECT_GT(normalized.value(), 0.4);
  EXPECT_LT(normalized.value(), 1.6);
}
INSTANTIATE_TEST_SUITE_P(Seeds, LoadTest, ::testing::Values(1U, 2U, 3U));

// ------------------------------------------------------------------------------------------- when a sensor fails

struct Fault : FiltersTest
{
  Effects all{.rotor_lag = true, .noise = true, .mismatch = true, .wind = true, .seed = 1};

  struct Seen
  {
    double position{0}, tilt{0}, wind{0}, mass{0};  ///< the most that a formation which was given was off, m/s and of the mass
    double silence{0};            ///< s, the longest without one
    bool   at_end{false};
  };
  /// The filters look at a loop that does not listen to them, from @p from s of it on.
  Seen watchTheLoop(double from, const std::function<bool(double, test::Part, int)>& silent, double renewed = 1e9)
  {
    std::optional<test::Onboard> onboard;
    Seen                         seen;
    double                       quiet = 0;
    test::fly(vehicle, loop, {.effects = all, .told = true, .hold = 3.0, .watch = [&](double now, const Plant& plant) {
      if (!onboard) {
        onboard.emplace(plant, vehicle, all);
        onboard->silent = silent;
      }
      if (std::abs(now - renewed) < 1e-6) {
        onboard->load = LoadFilter(vehicle);
      }
      onboard->step(now);
      if (now < from) {
        return;
      }
      // as the node: what is given out is of now, each 2 ms with the IMU
      if (onboard->k % 2 == 0) {
        return;
      }
      const auto got = std::abs(onboard->load.time() - now) < 1e-6 ? onboard->load.formation() : std::nullopt;
      quiet = got ? 0 : quiet + 2 * Plant::kStep;
      seen.silence = std::max(seen.silence, quiet);
      seen.at_end = got.has_value();
      if (got) {
        const State truth = plant.formation();
        seen.position = std::max(seen.position, (part(*got, at::position) - part(truth, at::position)).norm());
        seen.wind = std::max(seen.wind, (onboard->load.outside().wind - plant.wind()).norm());
        seen.mass = std::max(seen.mass, std::abs(onboard->load.outside().load_mass / plant.loadMass() - 1));
        seen.tilt = std::max(seen.tilt, turn(attitude(*got), attitude(truth)) / kDegree);
      }
    }});
    std::printf("off by %.1f cm, %.1f deg, %.1f m/s, %.0f %% of the mass; silent for %.2f s\n", 100 * seen.position, seen.tilt, seen.wind,
                100 * seen.mass, seen.silence);
    return seen;
  }
};

TEST_F(Fault, AnAircraftThatIsSilentForASecondOfTheLoopDoesNotSpoilTheLoad)
{
  const Seen seen = watchTheLoop(4.5, [](double now, test::Part part, int i) { return part == test::Part::odometry && i == 0 && now > 5 && now < 6; });
  EXPECT_LT(seen.position, 0.15);
  EXPECT_LT(seen.tilt, 5.0);
  EXPECT_NEAR(seen.silence, 0.8, 0.1);  // it says so
}

TEST_F(Fault, NeitherDoLoadCellsThatStop)
{
  const Seen seen = watchTheLoop(4.5, [](double now, test::Part part, int) { return part == test::Part::cell && now > 5 && now < 6; });
  EXPECT_LT(seen.position, 0.15);
  EXPECT_LT(seen.tilt, 5.0);
  EXPECT_NEAR(seen.silence, 0.8, 0.1);
}

TEST_F(Fault, ALoadCellThatStopsForGoodIsSaid)
{
  EXPECT_FALSE(watchTheLoop(1.0, [](double now, test::Part part, int i) { return part == test::Part::cell && i == 2 && now > 1; }).at_end);
}

TEST_F(Fault, AGapOfTheLoadsImuAtTheTopOfTheLoopIsBridged)
{
  for (const double gap : {0.05, 0.09, 0.12, 0.25}) {
    const Seen seen = watchTheLoop(5.5, [&](double now, test::Part part, int) { return part == test::Part::load_imu && now > 6 && now < 6 + gap; });
    EXPECT_LT(seen.position, 0.15) << gap;
    EXPECT_LT(seen.tilt, gap < 0.2 ? 5.0 : 10.0) << gap;
    EXPECT_NEAR(seen.silence, gap, 0.005);
  }
}

// It can only start as a load that hangs still. Anywhere else it waits for that.
TEST_F(Fault, ANewFilterInTheMiddleOfTheLoopDoesNotGuess)
{
  const Seen seen = watchTheLoop(6.0, [](double, test::Part, int) { return false; }, 6.0);
  EXPECT_LT(seen.position, 0.15);
  EXPECT_LT(seen.tilt, 8.0);
  EXPECT_TRUE(seen.at_end);
}

// It knows no pushes. A storm that is not there would make the MPC lean all aircraft against it.
TEST_F(Fault, APushOnTheLoadIsNotTakenForAStorm)
{
  for (const double newtons : {5.0, 10.0}) {
    all.push = Spell{2.0, 2.5, newtons * Vec3(0.6, 0.8, 0)};
    loop = Plan::hover(vehicle, {0, 0, 5});
    const Seen seen = watchTheLoop(1.0, [](double, test::Part, int) { return false; });
    EXPECT_LT(seen.position, 0.10) << newtons;
    EXPECT_LT(seen.tilt, 4.0) << newtons;
    EXPECT_LT(seen.wind, 3.0) << newtons;
    EXPECT_LT(seen.mass, 0.10) << newtons;
  }
}

/// The filters on a plant that hangs still, with noise.
struct StillFault : FiltersTest
{
  Plant         plant{vehicle, MODEL_FILE, noisy};
  test::Onboard onboard;
  double        now{0};

  StillFault() : onboard((plant.reset(Plan::hover(vehicle, {0, 0, 5}).state(0)), plant), vehicle, noisy) {}
  void run(double seconds)
  {
    for (const double end = now + seconds; now < end - 1e-9; now += Plant::kStep) {
      onboard.step(now);
    }
  }
  double loadOff() const
  {
    return (part(onboard.load.formation().value(), at::position) - part(plant.formation(), at::position)).norm();
  }
  double uavOff() const
  {
    return (onboard.uavs[0].state().value().position - plant.uav(0).position).norm();
  }
};

TEST_F(StillFault, OneSampleThatCannotBeIsNotBelieved)
{
  run(3.0);
  const double mass = onboard.load.outside().load_mass;
  const auto   expectSound = [&](const char* what) {
    run(0.002);
    EXPECT_LT(loadOff(), 0.04) << what;
    EXPECT_LT(uavOff(), 0.04) << what;
    EXPECT_NEAR(onboard.load.outside().load_mass, mass, 0.02) << what;
    run(0.5);
    EXPECT_LT(loadOff(), 0.04) << what << ", later";
    EXPECT_LT(uavOff(), 0.04) << what << ", later";
  };
  const double last = now - Plant::kStep;
  onboard.load.range(0, last, 1000.0);
  expectSound("range");
  onboard.load.tension(0, now, 500.0);
  onboard.load.imu(now, {Vec3::Zero(), Vec3(0, 0, vehicle.gravity)});
  expectSound("load cell");
  Fix fix = onboard.sensors.fix(0);
  fix.position.x() += 10;
  onboard.uavs[0].fix(now, fix);
  expectSound("fix");
  const Imu wild{Vec3::Zero(), Vec3(1e160, 0, 0)};
  onboard.uavs[0].imu(now, wild);
  onboard.load.imu(now, wild);
  expectSound("imu");
}

// What is refused may be right, and the estimate wrong: then it has to be believed in the end.
TEST_F(StillFault, AFixThatKeepsSayingSoIsBelieved)
{
  run(1.0);
  for (int n = 0; n < 50; ++n) {
    now += 0.02;
    onboard.uavs[0].imu(now, onboard.sensors.uavImu(0));
    Fix fix = onboard.sensors.fix(0);
    fix.position.x() += 5;
    onboard.uavs[0].fix(now, fix);
  }
  EXPECT_NEAR(onboard.uavs[0].state()->position.x() - plant.uav(0).position.x(), 5, 0.1);
}

TEST_F(StillFault, AFixCountsOnce)
{
  run(1.0);
  UavFilter once = onboard.uavs[0], often = onboard.uavs[0];
  Fix       fix = onboard.sensors.fix(0);
  fix.position.x() += 0.09;
  for (int n = 0; n < 5; ++n) {
    if (n == 0) {
      once.fix(now, fix);
    }
    often.fix(now, fix);
  }
  EXPECT_EQ(once.state()->position, often.state()->position);
}

TEST_F(StillFault, AnOlderSampleOfAnAircraftDoesNotReplaceANewer)
{
  run(1.0);
  UavState old = *onboard.uavs[0].state();
  old.position.x() += 1.0;
  onboard.load.uav(0, now - 0.02, old);
  run(0.1);
  EXPECT_LT(loadOff(), 0.04);
}

// The IMU alone does not carry it that long. It notices, and starts again.
TEST_F(StillFault, AnAircraftThatComesBackAfterLongIsHeard)
{
  run(1.0);
  onboard.silent = [](double, test::Part part, int i) { return part == test::Part::odometry && i > 0; };
  run(20.0);
  EXPECT_FALSE(onboard.load.formation());
  onboard.silent = [](double, test::Part, int) { return false; };
  run(1.0);
  EXPECT_LT(loadOff(), 0.04);
}

// 20 cm and 10 degrees off at the first sample.
TEST_F(StillFault, AWrongStartIsForgottenInASecond)
{
  LoadFilter filter(vehicle);
  const auto feed = [&](double time, const Vec3& off, const Eigen::Quaterniond& tilt) {
    for (int i = 0; i < 4; ++i) {
      UavState uav = plant.uav(i);
      uav.position += off;
      filter.uav(i, time, uav);
      filter.tension(i, time, onboard.sensors.tension(i));
    }
    Imu imu = onboard.sensors.loadImu();
    imu.accelerometer = tilt * imu.accelerometer;
    filter.imu(time, imu);
    for (int i = 0; i < 4; ++i) {
      filter.range(i, time, onboard.sensors.range(i));
    }
  };
  feed(0.0, Vec3(0.2, 0, 0), Eigen::Quaterniond(Eigen::AngleAxisd(10 * kDegree, Vec3::UnitY())));
  for (int k = 1; k < 500; ++k) {
    feed(0.002 * k, Vec3::Zero(), Eigen::Quaterniond::Identity());
  }
  const State got = filter.formation().value();
  EXPECT_LT((part(got, at::position) - part(plant.formation(), at::position)).norm(), 0.03);
  EXPECT_LT(turn(attitude(got), attitude(plant.formation())), 1.0 * kDegree);
}

// Everything falls, and no cable pulls: its length and its direction say nothing then.
TEST_F(StillFault, SlackCablesDoNotSpoilTheLoad)
{
  run(2.0);
  double least = 1e9;
  for (int k = 0; k < 700; ++k, now += Plant::kStep) {
    plant.step({});
    onboard.step(now);
    for (int i = 0; i < 4; ++i) {
      least = std::min(least, plant.tension(i));
    }
  }
  EXPECT_EQ(least, 0.0);
  EXPECT_LT(loadOff(), 0.05);
}

}  // namespace
