// The filters against the truth of a flight that does not listen to them.
#include "flight.h"
#include "slung_load/sensors.h"
#include "slung_load/uav_filter.h"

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

}  // namespace
