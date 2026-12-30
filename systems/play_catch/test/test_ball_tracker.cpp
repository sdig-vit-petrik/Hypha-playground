// The tracker, on throws of the kid as the sensors have them. No aircraft: the ball falls to the ground.

#include "play_catch/ball_tracker.h"
#include "play_catch/kid.h"
#include "play_catch/sensors.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <future>
#include <iterator>
#include <limits>
#include <vector>

namespace {

using namespace play_catch;

const Setup kSetup = Setup::load(WORLD_FILE);

double percentile(std::vector<double> values, double part)
{
  std::ranges::sort(values);
  return values[static_cast<size_t>(part * static_cast<double>(values.size() - 1))];
}

struct Throws
{
  std::vector<double> release_late;             ///< s, per throw
  std::vector<double> after_450_ms, after_600;  ///< m that the landing point is off
};

/// Plays @p count throws and compares. @p silent: no distances from 0.2 s to 0.4 s after each release.
Throws play(unsigned seed, int count, bool silent = false)
{
  const Effects effects{.noise = true, .mismatch = true, .seed = seed};
  Plant         plant(kSetup, effects);
  Kid           kid(kSetup, seed);
  Sensors       sensors(plant, kSetup, effects);
  BallTracker   tracker(kSetup);
  Throws        result;
  plant.reset(Vec3(5, 0, 1.3));
  double released = -1, landing = -1;
  Vec2   land;
  bool   had = true, noticed = true;
  int    done = 0;
  for (long k = 0; (done < count || plant.time() < released + 0.7) && plant.time() < 100; ++k) {
    kid.act(plant);
    plant.step({});
    kid.judge(plant);
    const double now = plant.time();
    if (had && !kid.hasBall()) {
      released = now;
      noticed = false;
      Flight flight = plant.ball();  // where it will be, truly
      double t = 0;
      while (flight.velocity.z() > 0 || flight.position.z() > kSetup.wait.z()) {
        flight.fly(kSetup, 0.001);
        t += 0.001;
      }
      land = flight.position.head<2>();
      landing = now + t;
      ++done;
    }
    had = kid.hasBall();
    if (k % 5 == 0) {
      tracker.push(now, sensors.ballPush());
    }
    if (k % 20 == 0) {
      const auto sample = sensors.ranges();
      const bool hush = silent && released >= 0 && now > released + 0.2 && now < released + 0.4;
      if (sample && !hush) {
        tracker.ranges(sample->time, sample->ranges);
      }
    }
    const BallState state = tracker.state();
    EXPECT_TRUE(state.ball.position.allFinite());
    if (!noticed && state.flying) {
      noticed = true;
      result.release_late.push_back(now - released);
    }
    const auto off = [&](std::vector<double>& to) {
      const auto crossing = tracker.crossing(kSetup.wait.z());
      if (!crossing) {
        ADD_FAILURE() << "no crossing " << now - released << " s after the release";
        return;
      }
      EXPECT_NEAR(crossing->time, landing, 0.15);
      to.push_back((crossing->place - land).norm());
    };
    if (released >= 0 && std::abs(now - released - 0.45) < 5e-4) {
      off(result.after_450_ms);
    }
    if (released >= 0 && std::abs(now - released - 0.6) < 5e-4) {
      off(result.after_600);
    }
  }
  return result;
}

/// play() for the seeds from 1 on, each in a thread of its own.
std::vector<Throws> playAll(unsigned seeds, int count, bool silent = false)
{
  std::vector<std::future<Throws>> underway;
  for (unsigned seed = 1; seed <= seeds; ++seed) {
    underway.push_back(std::async(std::launch::async, play, seed, count, silent));
  }
  std::vector<Throws> all;
  std::ranges::transform(underway, std::back_inserter(all), [](auto& one) { return one.get(); });
  return all;
}

TEST(BallTracker, KnowsWhereTheBallWillComeDown)
{
  std::vector<double> early, late, release;
  for (const Throws& throws : playAll(20, 4)) {
    early.insert(early.end(), throws.after_450_ms.begin(), throws.after_450_ms.end());
    late.insert(late.end(), throws.after_600.begin(), throws.after_600.end());
    release.insert(release.end(), throws.release_late.begin(), throws.release_late.end());
  }
  ASSERT_GE(early.size(), 60);
  RecordProperty("median_cm_after_450_ms", std::to_string(100 * percentile(early, 0.5)));
  EXPECT_LT(percentile(early, 0.5), 0.22);
  EXPECT_LT(percentile(early, 0.9), 0.40);
  EXPECT_LT(percentile(late, 0.5), 0.18);
  EXPECT_LT(percentile(release, 1.0), 0.04);
}

/// While the ball lies in the net the aircraft know where it is. That is where the next one will come down, too.
TEST(BallTracker, LearnsHowFarOffTheStationsAre)
{
  std::array<std::vector<double>, 2> off;
  for (const bool told : {false, true}) {
    for (unsigned seed = 1; seed <= 100; ++seed) {
      slung_load::Random random(seed);
      Ranges             bias;
      std::ranges::generate(bias, [&] { return kSetup.range_bias * random.normal(); });
      BallTracker tracker(kSetup);
      double      time = 0;
      const auto  measure = [&](const Vec3& ball) {
        Ranges ranges;
        for (int s = 0; s < kStations; ++s) {
          ranges[s] = (ball - kSetup.stations[s]).norm() + bias[s] + kSetup.range_noise * random.normal();
        }
        tracker.ranges(time, ranges);
      };
      for (const Vec3& place : {Vec3(kSetup.wait - Vec3(0, 0, 0.4)), Vec3(5, 0, 1.3)}) {  // it lies in the net, then the kid has it
        for (int k = 0; k < 100; ++k) {
          time += 0.02;
          tracker.push(time, 9.81);
          measure(place);
          if (told && k == 50 && place.x() < 1) {
            tracker.lies(place + 0.03 * random.normal3(), 0.05);
          }
        }
      }
      Kid              kid(kSetup, seed);
      const Kid::Throw t = kid.draw(true);
      Flight           ball = t.release;
      const double     released = time;
      while (time < released + 0.6) {
        time += 0.005;
        ball.fly(kSetup, 0.005);
        tracker.push(time, 2.0);
        if (std::lround((time - released) / 0.005) % 4 == 0) {
          measure(ball.position);
        }
      }
      const auto crossing = tracker.crossing(kSetup.wait.z());
      ASSERT_TRUE(crossing) << seed;
      off[told].push_back((crossing->place - t.aim.head<2>()).norm());
    }
  }
  RecordProperty("untold_and_told_cm", std::to_string(100 * percentile(off[0], 0.5)) + " " + std::to_string(100 * percentile(off[1], 0.5)));
  EXPECT_LT(percentile(off[1], 0.5), 0.8 * percentile(off[0], 0.5));
}

/// Two throws of the kid as the stations and the ball's own accelerometer have them, without a plant. @p back: between the
/// two the ball lies in the net, which then swings it back to the kid. How far the landing point is off 0.5 s after the second release,
/// in m and in the deviations that the tracker claims.
std::array<double, 2> secondThrow(unsigned seed, bool back)
{
  slung_load::Random random(seed);
  Ranges             bias;
  std::ranges::generate(bias, [&] { return kSetup.range_bias * random.normal(); });
  Kid         kid(kSetup, seed);
  BallTracker tracker(kSetup);
  long        k = 0;
  const auto  sample = [&](const Vec3& ball, double push) {
    const double time = 0.005 * static_cast<double>(++k);
    tracker.push(time, push);
    if (k % 4 == 0) {
      Ranges ranges;
      for (int s = 0; s < kStations; ++s) {
        ranges[s] = (ball - kSetup.stations[s]).norm() + bias[s] + kSetup.range_noise * random.normal();
      }
      tracker.ranges(time, ranges);
    }
  };
  const auto fly = [&](double length) {
    const Kid::Throw t = kid.draw(true);
    Flight           ball = t.release;
    for (int n = 0; n < 400; ++n) {
      sample(t.release.position, 9.81);
    }
    for (double flown = 0; flown < length; flown += 0.005) {
      ball.fly(kSetup, 0.005);
      sample(ball.position, kSetup.ballDrag() * ball.velocity.squaredNorm());
    }
    return Vec2(t.aim.head<2>());
  };
  fly(0.9);
  if (back) {
    Flight ball{kSetup.wait - Vec3(0, 0, 0.4), Vec3::Zero()};
    for (int n = 0; n < 400; ++n) {
      if (n == 200) {
        tracker.lies(ball.position, 0.05);
      }
      sample(ball.position, 9.81);
    }
    const Vec3 swing(16, 0, 17);  // for 0.3 s
    for (int n = 0; n < 60; ++n) {
      ball.position += 0.005 * ball.velocity;
      ball.velocity += 0.005 * swing;
      sample(ball.position, 23.0);
    }
    while (ball.position.x() < kSetup.kid.at.x()) {
      ball.fly(kSetup, 0.005);
      sample(ball.position, kSetup.ballDrag() * ball.velocity.squaredNorm());
    }
  }
  const Vec2 aim = fly(0.5);
  const auto crossing = tracker.crossing(kSetup.wait.z());
  if (!crossing) {
    ADD_FAILURE() << "no crossing, seed " << seed;
    return {};
  }
  const double off = (crossing->place - aim).norm();
  return {off, off / crossing->deviation()};
}

/// A ball that the air slows more than the file says is felt to be so by its accelerometer, and the kid's third throw is foreseen with that.
TEST(BallTracker, LearnsHowMuchTheAirSlowsTheBall)
{
  for (const double factor : {0.6, 1.0, 1.6}) {
    auto world = kSetup;
    world.ball.drag_area *= factor;
    slung_load::Random random(3);
    BallTracker        tracker(kSetup);
    double             time = 0;
    for (int flight = 0; flight < 3; ++flight) {
      Flight ball{Vec3(5, 0, 1.3), Vec3(-4.9, 0.2, 5.6)};
      for (int k = 0; k < 600; ++k) {
        const bool flies = k > 400;
        if (flies) {
          ball.fly(world, 0.005);
        }
        time += 0.005;
        tracker.push(time, flies ? world.ballDrag() * ball.velocity.squaredNorm() + 0.1 * random.normal() : 9.81);
        if (k % 4 == 0) {
          Ranges ranges;
          std::ranges::transform(kSetup.stations, ranges.begin(), [&](const Vec3& station) { return (ball.position - station).norm() + 0.1 * random.normal(); });
          tracker.ranges(time, ranges);
        }
      }
    }
    EXPECT_NEAR(tracker.state().drag, factor, 0.1 * factor);
  }
}

/// When the ball leaves the net it is far from where it lay, and the stations are not to blame for that.
TEST(BallTracker, TheThrowBackTeachesNothingWrong)
{
  std::array<std::vector<double>, 2> off, claimed;
  for (const bool back : {false, true}) {
    for (unsigned seed = 1; seed <= 200; ++seed) {
      const auto [m, deviations] = secondThrow(seed, back);
      off[back].push_back(m);
      claimed[back].push_back(deviations);
    }
  }
  RecordProperty("median_cm", std::to_string(100 * percentile(off[0], 0.5)) + " " + std::to_string(100 * percentile(off[1], 0.5)));
  EXPECT_LT(percentile(off[1], 0.5), 1.1 * percentile(off[0], 0.5));
  EXPECT_LT(percentile(claimed[1], 0.9), 2.6) << "it claims to know better than it does";
}

TEST(BallTracker, GoesOnWithoutTheStationsForAWhile)
{
  std::vector<double> off;
  for (const Throws& throws : playAll(10, 2, true)) {
    off.insert(off.end(), throws.after_600.begin(), throws.after_600.end());
  }
  ASSERT_GE(off.size(), 15);
  EXPECT_LT(percentile(off, 0.5), 0.35);
}

TEST(BallTracker, LeavesOutWhatCannotBe)
{
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  BallTracker      tracker(kSetup);
  tracker.push(kNan, 9.8);
  tracker.push(1.0, kNan);
  tracker.ranges(kNan, {4, 4, 4, 4});
  tracker.ranges(1.0, {4, kNan, 4, 4});
  tracker.ranges(1.0, {4, 4e9, 4, 4});
  tracker.lies(Vec3(kNan, 0, 0), 0.1);
  EXPECT_TRUE(tracker.state().ball.position.allFinite());
  EXPECT_FALSE(tracker.state().flying);
  EXPECT_FALSE(tracker.crossing(2.0));
}

}  // namespace
