// The nodes without a bus: hypha::testing::StepHarness runs their step() on what the test delivers. The parameter files are those
// of config/.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "play_catch/catch_sim.h"
#include "play_catch/controller.h"
#include "play_catch/estimator.h"
#include "play_catch/messages.h"
#include "play_catch/planner.h"
#include "play_catch/tracker.h"
#include "play_catch/view.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <limits>
#include <regex>
#include <sstream>

namespace {

using namespace play_catch;
using hypha::testing::StepHarness;
using slung_load::seconds;

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

const Setup kSetup = Setup::load(WORLD_FILE);

std::string configFile(const std::string& name)
{
  return std::string(CONFIG_DIR) + "/" + name;
}

/// @p time in s, after a start at 100 s.
hypha::Time at(double time)
{
  return hypha::Time::fromSeconds(100.0 + time);
}

hypha::CycleTime stepAt(double time)
{
  hypha::CycleTime out;
  out.now = at(time);
  out.stamp = hypha::toRosTime(out.now);
  return out;
}

template <typename Message>
Message stamped(Message message, double time)
{
  message.header.stamp = hypha::toRosTime(at(time));
  return message;
}

// --- messages

TEST(Messages, TheBallSurvivesTheRoundTrip)
{
  BallState state{.flying = true, .flights = 7, .time = 102.25, .ball = {{1, 2, 3}, {-4, 5, 6}}, .deviation = 0.1};
  Crossing  meet{103.5, {0.25, -0.5}, Eigen::Matrix2d{{0.04, 0.01}, {0.01, 0.09}}};
  const auto message = toMessage(state, meet);
  const auto back = fromMessage(message);
  ASSERT_TRUE(back);
  EXPECT_TRUE(back->ball.flying);
  EXPECT_EQ(back->ball.flights, 7);
  EXPECT_NEAR(back->ball.time, 102.25, 1e-8);
  EXPECT_EQ(back->ball.ball.position, state.ball.position);
  EXPECT_EQ(back->ball.ball.velocity, state.ball.velocity);
  EXPECT_EQ(back->ball.deviation, 0.1);
  ASSERT_TRUE(back->meet);
  EXPECT_NEAR(back->meet->time, 103.5, 1e-8);
  EXPECT_EQ(back->meet->place, meet.place);
  EXPECT_NEAR(back->meet->deviation(), meet.deviation(), 1e-12);
  EXPECT_FALSE(fromMessage(toMessage(state, std::nullopt))->meet);
}

TEST(Messages, ABallThatIsNotFiniteIsNone)
{
  const auto good = toMessage(BallState{}, Crossing{1, {0, 0}, Eigen::Matrix2d::Identity()});
  ASSERT_TRUE(fromMessage(good));
  const auto refused = [&](const char* what, const auto& spoil) {
    auto message = good;
    spoil(message);
    EXPECT_FALSE(fromMessage(message)) << what;
  };
  refused("position", [](auto& m) { m.position.y = kNan; });
  refused("velocity", [](auto& m) { m.velocity.z = kNan; });
  refused("deviation", [](auto& m) { m.deviation = kNan; });
  refused("meet place", [](auto& m) { m.meet_place[1] = kNan; });
  refused("meet covariance", [](auto& m) { m.meet_covariance[0] = kNan; });
}

// --- the world

struct World
{
  hypha::ConfigContext configuration{configFile("catch_sim.toml")};
  CatchSim             node;
  StepHarness          harness{node};
  long                 steps{0};

  /// Rotors that carry each aircraft and its share of the net. Those of aircraft @p silent say nothing.
  void step(int silent = -1)
  {
    slung_load_msgs::RotorSpeeds speeds;
    speeds.speed.fill(kSetup.aircraft.speedOf((kSetup.aircraft.uav_mass + 0.01) * kSetup.aircraft.gravity / 4));
    for (int i = 0; i < kAircraft; ++i) {
      if (i != silent) {
        harness.deliver(node.rotors[i], speeds, at(0.001 * steps));
      }
    }
    harness.step(node, stepAt(0.001 * steps++));
  }
};

TEST(CatchSim, EverythingIsHeldStillUntilAllThreeAircraftFly)
{
  World      world;
  const Vec3 start = world.node.plant().aircraft(0).position;
  int        pushes = 0;
  for (int k = 0; k < 200; ++k) {
    world.step(1);
    for (const auto& push : world.harness.sent(world.node.ball_push)) {
      EXPECT_NEAR(push.size, 9.81, 1.0);  // it lies in the hand
      ++pushes;
    }
    for (const auto& imu : world.harness.sent(world.node.imu[0])) {
      EXPECT_NEAR(imu.linear_acceleration.z, 9.81, 1.5);
    }
  }
  EXPECT_EQ(pushes, 40);
  EXPECT_EQ(world.node.plant().aircraft(0).position, start);
  for (int k = 0; k < 200; ++k) {
    world.step();
  }
  EXPECT_NE(world.node.plant().aircraft(0).position, start);
  // the net and the ball are where they are
  EXPECT_LT((world.node.plant().ball().position - Vec3(5, 0, 1.3)).norm(), 0.3);
}

TEST(CatchSim, DistancesArriveLateWithTheTimeAtWhichTheyWereMeasured)
{
  World world;
  int   arrived = 0;
  for (int k = 0; k < 400; ++k) {
    world.step();
    for (const auto& ranges : world.harness.sent(world.node.ball_ranges)) {
      EXPECT_NEAR(at(0.001 * k).seconds() - seconds(ranges.header.stamp), kSetup.late, 0.0205);
      ++arrived;
    }
  }
  EXPECT_GE(arrived, 15);
}

TEST(CatchSim, TheButtonThrows)
{
  World world;
  bool  flew = false;
  for (int k = 0; k < 1500; ++k) {
    if (k == 300) {
      std_msgs::Bool button;
      button.data = false;
      world.harness.deliver(world.node.throw_now, button, at(0.001 * k));
    }
    world.step();
    const bool flies = world.node.plant().ballSpecificForce().norm() < 5 && k > 50;
    EXPECT_FALSE(flies && k < 300);
    flew = flew || flies;
  }
  EXPECT_TRUE(flew);  // alone it waits for longer
}

// --- what flies

TEST(Tracker, SaysWhereTheBallIsAndLeavesOutWhatIsNotFinite)
{
  hypha::ConfigContext configuration{configFile("ball_tracker.toml")};
  Tracker              node;
  StepHarness          harness{node};
  const Vec3           hand(kSetup.kid.at.x(), kSetup.kid.at.y(), kSetup.kid.hand_height);
  int                  sent = 0;
  for (int k = 0; k < 400; ++k) {
    const double                 time = 0.005 * k;
    play_catch_msgs::BallPush    push;
    push.size = k % 50 == 7 ? kNan : 9.81;
    harness.set(node.push, {stamped(push, time)});
    slung_load_msgs::Ranges ranges;
    for (int s = 0; s < kStations; ++s) {
      ranges.range[s] = k % 40 == 20 ? kNan : (hand - kSetup.stations[s]).norm();
    }
    harness.set(node.ranges, k % 4 == 0 ? std::vector{stamped(ranges, time)} : std::vector<slung_load_msgs::Ranges>{});
    harness.step(node, stepAt(time));
    for (const auto& message : harness.sent(node.state)) {
      ++sent;
      const auto ball = fromMessage(message);
      ASSERT_TRUE(ball);
      EXPECT_FALSE(ball->ball.flying);
      if (k > 200) {
        EXPECT_LT((ball->ball.ball.position - hand).norm(), 0.3);
      }
    }
  }
  EXPECT_EQ(sent, 100);
}

struct Planning
{
  explicit Planning(const std::string& file = "catch_planner.toml") : configuration(configFile(file)) {}

  hypha::ConfigContext configuration;
  Planner              node;
  StepHarness          harness{node};
  double               time{0};
  int                  silent{-1};

  void step(const play_catch_msgs::BallState& ball)
  {
    for (int i = 0; i < kAircraft; ++i) {
      if (i == silent) {
        continue;
      }
      const UavState state{placeOf(kSetup, {kSetup.wait + Vec3(0, 0, 0.375), Vec2::Zero(), 0.9}, i), Vec3::Zero(), Eigen::Quaterniond::Identity(), Vec3::Zero()};
      harness.deliver(node.odometry[i], stamped(slung_load::toMessage(state), time), at(time));
    }
    harness.set(node.ball, {stamped(ball, time)});
    harness.step(node, stepAt(time));
    time += 0.02;
  }
  double farthest() const
  {
    double most = 0;
    for (int i = 0; i < kAircraft; ++i) {
      for (const auto& message : harness.sent(node.paths[i])) {
        const auto path = slung_load::fromMessage(message);
        const Vec3 first = path->knots.front().position;
        for (const auto& knot : path->knots) {
          most = std::max(most, (knot.position - first).norm());
        }
      }
    }
    return most;
  }
};

class PlannerOfEachKind : public ::testing::TestWithParam<const char*>
{};
INSTANTIATE_TEST_SUITE_P(Planner, PlannerOfEachKind, ::testing::Values("catch_planner.toml", "catch_planner_flow.toml", "catch_planner_stroke.toml"));

TEST_P(PlannerOfEachKind, SendsEachAircraftItsPath)
{
  Planning   planning(GetParam());
  const auto lies = toMessage(BallState{.ball = {{5, 0, 1.3}, Vec3::Zero()}}, std::nullopt);
  planning.step(lies);
  for (const auto& paths : planning.node.paths) {
    ASSERT_EQ(planning.harness.sent(paths).size(), 1U);
    EXPECT_TRUE(slung_load::fromMessage(planning.harness.sent(paths)[0]));
  }
  EXPECT_LT(planning.farthest(), 1e-6);

  const double   release = at(planning.time).seconds();
  const BallState flying{.flying = true, .flights = 1, .time = release, .ball = {{5, 0, 1.3}, {-4.5, 0, 5.5}}, .deviation = 0.1};
  const auto middle = [&] {
    Vec3 sum = Vec3::Zero();
    for (const auto& paths : planning.node.paths) {
      sum += slung_load::fromMessage(planning.harness.sent(paths)[0])->knots.front().position / kAircraft;
    }
    return sum;
  };
  planning.step(toMessage(flying, Crossing{release + 1.1, {0.5, 0.3}, 0.01 * Eigen::Matrix2d::Identity()}));
  const Vec3 before = middle();
  while (at(planning.time).seconds() < release + 1.0) {
    planning.step(toMessage(flying, Crossing{release + 1.1, {0.5, 0.3}, 0.01 * Eigen::Matrix2d::Identity()}));
  }
  EXPECT_GT((middle() - before).head<2>().dot(Vec2(0.5, 0.3).normalized()), 0.2);  // it went to where the ball comes down
}

TEST(Planner, ANetworkThatIsNotThereIsAnErrorOfTheConfiguration)
{
  const auto folder = std::filesystem::path(::testing::TempDir()) / "play_catch_config";
  std::filesystem::copy(CONFIG_DIR, folder, std::filesystem::copy_options::recursive | std::filesystem::copy_options::overwrite_existing);
  std::filesystem::remove(folder / "flow.weights");
  {
    hypha::ConfigContext configuration{(folder / "catch_planner_flow.toml").string()};
    EXPECT_THROW(Planner(), hypha::ConfigError);
    Network({3, 2}).save(folder / "flow.weights");
    EXPECT_THROW(Planner(), hypha::ConfigError);
  }
  std::filesystem::remove_all(folder);
}

/// The node with the network says when the network flies; that without it does not know the word.
TEST(Planner, TheNetworkFliesWhileTheBallDoes)
{
  Planning planning("catch_planner_flow.toml");
  planning.step(toMessage(BallState{.ball = {{5, 0, 1.3}, Vec3::Zero()}}, std::nullopt));
  ASSERT_EQ(planning.harness.sent(planning.node.phase).size(), 1U);
  EXPECT_EQ(planning.harness.sent(planning.node.phase)[0].data, "waiting");
  const double    release = at(planning.time).seconds();
  const BallState flying{.flying = true, .flights = 1, .time = release, .ball = {{5, 0, 1.3}, {-4.5, 0, 5.5}}, .deviation = 0.1};
  planning.step(toMessage(flying, Crossing{release + 1.1, {0.5, 0.3}, 0.01 * Eigen::Matrix2d::Identity()}));
  ASSERT_EQ(planning.harness.sent(planning.node.phase).size(), 1U);
  EXPECT_EQ(planning.harness.sent(planning.node.phase)[0].data, "flowing");
}

TEST_P(PlannerOfEachKind, WithoutOneOfTheAircraftOrTheBallItSendsNothing)
{
  Planning planning(GetParam());
  auto     ball = toMessage(BallState{}, std::nullopt);
  planning.silent = 2;
  planning.step(ball);
  EXPECT_TRUE(planning.harness.sent(planning.node.paths[0]).empty());
  planning.silent = -1;
  ball.position.x = kNan;
  planning.step(ball);
  EXPECT_TRUE(planning.harness.sent(planning.node.paths[0]).empty());
}

TEST(Estimator, SaysWhereTheAircraftIs)
{
  hypha::ConfigContext configuration{configFile("aircraft_estimator2.toml")};
  Estimator            node;
  StepHarness          harness{node};
  const Vec3           place(1, 2, 3);
  for (int k = 0; k < 500; ++k) {
    const double time = 0.002 * k;
    harness.set(node.imu, {stamped(slung_load::toMessage(slung_load::Imu{Vec3::Zero(), {0, 0, k == 77 ? kNan : 9.81}}), time)});
    harness.set(node.fix, k % 10 == 0 ? std::vector{stamped(slung_load::toMessage(slung_load::Fix{place, Vec3::Zero(), 0}), time)}
                                      : std::vector<slung_load_msgs::Fix>{});
    harness.step(node, stepAt(time));
    if (k < 10 || k == 77) {  // the first fix finds no sample of the IMU to be put level by
      EXPECT_TRUE(harness.sent(node.odometry).empty()) << k;
      continue;
    }
    ASSERT_EQ(harness.sent(node.odometry).size(), 1U) << k;
    EXPECT_LT((slung_load::fromMessage(harness.sent(node.odometry)[0]).position - place).norm(), 0.01);
  }
}

TEST(Controller, FliesItsPathAndNothingThatIsNone)
{
  hypha::ConfigContext configuration{configFile("aircraft_controller1.toml")};
  Controller           node;
  StepHarness          harness{node};
  const double         hover = kSetup.aircraft.speedOf(kSetup.aircraft.uav_mass * kSetup.aircraft.gravity / 4);
  UavState             state{Vec3(1, 2, 3), Vec3::Zero(), Eigen::Quaterniond::Identity(), Vec3::Zero()};
  const auto step = [&](double time) {
    harness.set(node.odometry, {stamped(slung_load::toMessage(state), time)});
    harness.deliver(node.imu, stamped(slung_load::toMessage(slung_load::Imu{Vec3::Zero(), {0, 0, 9.81}}), time), at(time));
    slung_load_msgs::RotorSpeeds counted;
    counted.speed.fill(hover);
    harness.deliver(node.counted, stamped(counted, time), at(time));
    harness.step(node, stepAt(time));
    return harness.sent(node.rotor_speeds);
  };
  EXPECT_TRUE(step(0).empty());
  Path path{at(0).seconds(), 0.02, {}};
  path.knots.assign(10, {state.position, Vec3::Zero(), Vec3::Zero(), Vec3::Zero()});
  auto spoilt = slung_load::toMessage(path);
  spoilt.position[3].x = kNan;
  harness.deliver(node.path, spoilt, at(0.002));
  EXPECT_TRUE(step(0.002).empty());
  harness.deliver(node.path, slung_load::toMessage(path), at(0.004));
  const auto sent = step(0.004);
  ASSERT_EQ(sent.size(), 1U);
  for (const double speed : sent[0].speed) {
    EXPECT_NEAR(speed, hover, 0.02 * hover);
  }
  state.velocity.x() = kNan;
  EXPECT_TRUE(step(0.006).empty());
}

/// What flies hears neither the truth nor of the kid, and of the throws only what the sensors say.
TEST(Configs, NothingThatFliesHearsTheTruth)
{
  const std::regex topic(R"re(topic\s*=\s*"([^"]+)")re");
  int              flying = 0;
  for (const auto& entry : std::filesystem::directory_iterator(CONFIG_DIR)) {
    const std::string name = entry.path().stem().string();
    if (name == "catch_sim" || name == "catch_view") {
      continue;
    }
    std::stringstream text;
    text << std::ifstream(entry.path()).rdbuf();
    const std::string all = text.str();
    int               topics = 0;
    for (std::sregex_iterator it(all.begin(), all.end(), topic), end; it != end; ++it, ++topics) {
      const std::string where = (*it)[1];
      EXPECT_FALSE(where.starts_with("/truth") || where.starts_with("/kid") || where.starts_with("/view") || where == "/throw") << name << " " << where;
    }
    flying += topics > 0;
  }
  EXPECT_EQ(flying, 10);  // the tracker, each of three planners, and an estimator and a controller for each aircraft
}

// --- the view

TEST(View, DrawsTheNetFromAircraftToAircraft)
{
  hypha::ConfigContext configuration{configFile("catch_view.toml")};
  CatchView            node;
  StepHarness          harness{node};
  Plant                plant(kSetup);
  plant.reset(kSetup.wait);
  harness.deliver(node.net, toMessage(plant.net(), kSetup.net.edges), at(0));
  for (int i = 0; i < kAircraft; ++i) {
    harness.deliver(node.aircraft[i], slung_load::toMessage(plant.aircraft(i)), at(0));
  }
  harness.step(node, stepAt(0));
  ASSERT_EQ(harness.sent(node.robot_description).size(), 1U);
  ASSERT_EQ(harness.sent(node.tf).size(), 1U);
  EXPECT_EQ(harness.sent(node.tf)[0].transforms.size(), 3U);
  ASSERT_EQ(harness.sent(node.net_lines).size(), 1U);
  const auto& poses = harness.sent(node.net_lines)[0].poses;
  double      longest = 0;
  const auto  place = [&](size_t k) { return slung_load::fromMessage(poses[k].pose.position); };
  for (size_t k = 1; k < poses.size(); ++k) {
    longest = std::max(longest, (place(k) - place(k - 1)).norm());
  }
  // no line that is not a thread or a string
  EXPECT_LT(longest, kSetup.net.string + 0.02);
  for (const Vec3& point : plant.net()) {
    double nearest = 1;
    for (size_t k = 0; k < poses.size(); ++k) {
      nearest = std::min(nearest, (place(k) - point).norm());
    }
    EXPECT_LT(nearest, 1e-9);
  }
  // a net that is none does not bring it down
  auto broken = toMessage(plant.net(), kSetup.net.edges);
  broken.points.pop_back();
  harness.deliver(node.net, broken, at(0.1));
  harness.step(node, stepAt(0.1));
  EXPECT_TRUE(harness.sent(node.net_lines).empty());
}

}  // namespace
