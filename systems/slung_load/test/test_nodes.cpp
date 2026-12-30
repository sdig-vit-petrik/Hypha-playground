// The nodes without a bus: hypha::testing::StepHarness runs their step() on what the test delivers. The parameter files
// are those of config/.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "slung_load/load_estimator.h"
#include "slung_load/mission.h"
#include "slung_load/mpc.h"
#include "slung_load/orders.h"
#include "slung_load/sim.h"
#include "slung_load/supervisor.h"
#include "slung_load/uav.h"
#include "slung_load/uav_estimator.h"

#include <gtest/gtest.h>

#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <utility>

namespace {

using namespace slung_load;
using hypha::testing::StepHarness;

constexpr int64_t kStart = 100'000'000'000;  // 100 s
constexpr double  kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double  kInf = std::numeric_limits<double>::infinity();

std::string configFile(const std::string& name)
{
  return std::string(CONFIG_DIR) + "/" + name;
}

hypha::Time after(int64_t nanos)
{
  return hypha::Time::fromNanos(kStart + nanos);
}

hypha::CycleTime stepAt(int64_t nanos)
{
  hypha::CycleTime time;
  time.now = after(nanos);
  time.stamp = hypha::toRosTime(time.now);
  return time;
}

State hoverState(const Vehicle& vehicle)
{
  return Plan::hover(vehicle, {-10, 0, 5}).state(0);
}

// --- messages

TEST(Messages, AUavStateSurvivesTheRoundTrip)
{
  const UavState state{{1, -2, 3}, {0.4, 0.5, -0.6}, Eigen::Quaterniond(0.9, 0.1, -0.3, 0.2).normalized(), {0.7, -0.8, 0.9}};
  const UavState back = fromMessage(toMessage(state));
  EXPECT_EQ(back.position, state.position);
  EXPECT_EQ(back.velocity, state.velocity);
  EXPECT_EQ(back.rate, state.rate);
  EXPECT_LT((back.attitude.coeffs() - state.attitude.coeffs()).norm(), 1e-12);
}

TEST(Messages, TheFormationSurvivesTheRoundTrip)
{
  State x;
  for (int k = 0; k < kStates; ++k) {
    x[k] = 0.1 * (k + 1);
  }
  normalize(x);
  for (int i = 0; i < kUavs; ++i) {
    x.segment<3>(at::cable_acceleration(i)).setZero();  // the message has none: nothing measures them
  }
  const auto  message = toMessage(x, {2.1, Vec3(1, -2, 0.5)});
  const State back = fromMessage(message);
  EXPECT_EQ(outsideOf(message).load_mass, 2.1);
  EXPECT_EQ(outsideOf(message).wind, Vec3(1, -2, 0.5));
  for (int k = 0; k < kStates; ++k) {
    EXPECT_NEAR(back[k], x[k], 1e-12) << "entry " << k;
  }
}

TEST(Messages, TheMeasurementsSurviveTheRoundTrip)
{
  const Imu imu = fromMessage(toMessage(Imu{{1, 2, 3}, {4, 5, 6}}));
  EXPECT_EQ(imu.gyro, Vec3(1, 2, 3));
  EXPECT_EQ(imu.accelerometer, Vec3(4, 5, 6));
  const Fix fix = fromMessage(toMessage(Fix{{1, 2, 3}, {4, 5, 6}, 0.7}));
  EXPECT_EQ(fix.position, Vec3(1, 2, 3));
  EXPECT_EQ(fix.velocity, Vec3(4, 5, 6));
  EXPECT_EQ(fix.heading, 0.7);
}

HookTrajectory path()
{
  HookTrajectory out{100.25, 0.05, {}};
  for (int k = 0; k < 3; ++k) {
    out.knots.push_back({{1.0 * k, 2, 3}, {4, 5.0 * k, 6}, {7, 8, 9.0 * k}, {-1.0 * k, -2, -3}});
  }
  return out;
}

TEST(Messages, AHookTrajectorySurvivesTheRoundTrip)
{
  const HookTrajectory in = path();
  const auto           back = fromMessage(toMessage(in));
  ASSERT_TRUE(back);
  EXPECT_NEAR(back->start, in.start, 1e-8);
  EXPECT_EQ(back->step, in.step);
  ASSERT_EQ(back->knots.size(), in.knots.size());
  for (size_t k = 0; k < in.knots.size(); ++k) {
    EXPECT_EQ(back->knots[k].position, in.knots[k].position);
    EXPECT_EQ(back->knots[k].velocity, in.knots[k].velocity);
    EXPECT_EQ(back->knots[k].acceleration, in.knots[k].acceleration);
    EXPECT_EQ(back->knots[k].pull, in.knots[k].pull);
  }
}

TEST(Messages, WhatIsNoTrajectoryGivesNothing)
{
  const slung_load_msgs::HookTrajectory good = toMessage(path());
  const auto refused = [&](const char* what, const auto& spoil) {
    slung_load_msgs::HookTrajectory message = good;
    spoil(message);
    EXPECT_FALSE(fromMessage(message)) << what;
  };
  refused("one knot", [](auto& m) {
    m.position.resize(1);
    m.velocity.resize(1);
    m.acceleration.resize(1);
    m.pull.resize(1);
  });
  refused("a position less", [](auto& m) { m.position.pop_back(); });
  refused("a velocity less", [](auto& m) { m.velocity.pop_back(); });
  refused("an acceleration less", [](auto& m) { m.acceleration.pop_back(); });
  refused("a pull less", [](auto& m) { m.pull.pop_back(); });
  refused("step 0", [](auto& m) { m.step = 0; });
  refused("step below 0", [](auto& m) { m.step = -0.05; });
  refused("step NaN", [](auto& m) { m.step = kNan; });
  refused("one that lasts for years", [](auto& m) { m.step = 1e9; });
  refused("a NaN position", [](auto& m) { m.position[1].x = kNan; });
  refused("an infinite velocity", [](auto& m) { m.velocity[1].y = kInf; });
  refused("a NaN acceleration", [](auto& m) { m.acceleration[2].z = kNan; });
  refused("a NaN pull", [](auto& m) { m.pull[0].x = kNan; });
}

// --- the simulator

/// A SlungLoadSim and its harness, stepped at 1 kHz.
struct Sim
{
  SlungLoadSim node;
  StepHarness  harness{node};
  int64_t      steps{0};

  int64_t now() const
  {
    return steps * 1'000'000;
  }
  void send(int i, const std::array<double, 4>& speed)
  {
    slung_load_msgs::RotorSpeeds message;
    for (size_t r = 0; r < 4; ++r) {
      message.speed[r] = speed[r];
    }
    harness.deliver(node.rotors[i], message, after(now()));
  }
  void step()
  {
    harness.step(node, stepAt(now()));
    ++steps;
  }
};

class SimStep : public ::testing::Test
{
protected:
  hypha::ConfigContext configuration{configFile("slung_load_sim.toml")};
  Vehicle              vehicle = Vehicle::load(configFile("vehicle.toml"));
  /// Each rotor's speed with which the four carry themselves and the load: near a hover.
  double                hover = vehicle.speedOf((vehicle.uav_mass + vehicle.load_mass / 4) * vehicle.gravity / 4);
  std::array<double, 4> hovering{hover, hover, hover, hover};
};

TEST_F(SimStep, EverythingIsHeldStillUntilAllFourAircraftSendSpeeds)
{
  Sim         sim;
  const State start = sim.node.plant().formation();
  const Vec3  uav1 = sim.node.plant().uav(0).position;
  for (int k = 0; k < 300; ++k) {
    for (int i = 0; i < 3; ++i) {
      sim.send(i, hovering);
    }
    sim.step();
    ASSERT_TRUE(sim.harness.sent(sim.node.airborne).empty()) << k;
  }
  EXPECT_EQ(sim.node.plant().formation(), start);
  EXPECT_EQ(sim.node.plant().uav(0).position, uav1);

  int sends = 0;
  for (int k = 0; k < 300; ++k) {
    for (int i = 0; i < 4; ++i) {
      sim.send(i, hovering);
    }
    sim.step();
    for (const auto& message : sim.harness.sent(sim.node.airborne)) {
      EXPECT_TRUE(message.data);
      ++sends;
    }
  }
  EXPECT_EQ(sends, 1);
  EXPECT_NE(sim.node.plant().formation(), start);
  EXPECT_NE(sim.node.plant().uav(0).position, uav1);
}

TEST_F(SimStep, TheRotorsOfASilentControllerStop)
{
  Sim sim;
  for (int i = 0; i < 4; ++i) {
    sim.send(i, hovering);
  }
  const auto height = [&](int i) { return sim.node.plant().uav(i).position.z(); };
  for (int k = 0; k < 600; ++k) {
    for (int i = 1; i < 4; ++i) {
      sim.send(i, hovering);
    }
    sim.step();
    if (k == 90) {  // within silence_ms = 100 the last speeds still count
      EXPECT_NEAR(height(0), height(2), 0.05);  // the rotors of one are up to 5 % stronger than of another
    }
  }
  for (int i = 1; i < 4; ++i) {
    EXPECT_LT(height(0), height(i) - 0.3) << "uav" << i + 1;
  }
}

TEST_F(SimStep, SpeedsThatAreNoneOrHugeAreNothingOrTheMost)
{
  const auto all = [](double v) { return std::array<double, 4>{v, v, v, v}; };
  Sim        wild, tame;
  const std::array<double, 4> sent{kNan, 1e30, -1e30, kInf};
  const std::array<double, 4> meant{0.0, vehicle.rotor_speed_max, 0.0, 0.0};
  for (int k = 0; k < 500; ++k) {
    for (int i = 0; i < 4; ++i) {
      wild.send(i, all(sent[i]));
      tame.send(i, all(meant[i]));
    }
    wild.step();
    tame.step();
    ASSERT_TRUE(wild.node.plant().formation().allFinite()) << k;
    for (int i = 0; i < 4; ++i) {
      ASSERT_TRUE(wild.node.plant().uav(i).position.allFinite()) << k;
    }
  }
  EXPECT_EQ(wild.node.plant().formation(), tame.node.plant().formation());
}

TEST_F(SimStep, EverySensorHasItsRate)
{
  Sim sim;
  for (int k = 0; k < 100; ++k) {
    sim.step();
    const auto expect = [&](auto& port, int every) { EXPECT_EQ(sim.harness.sent(port).size(), k % every == 0 ? 1U : 0U) << k; };
    expect(sim.node.formation, 5);
    expect(sim.node.least_tension, 5);
    expect(sim.node.load_imu, 2);
    expect(sim.node.ranges, 20);
    for (int i = 0; i < 4; ++i) {
      expect(sim.node.odometry[i], 2);
      expect(sim.node.imu[i], 2);
      expect(sim.node.tension[i], 2);
      expect(sim.node.counted[i], 2);
      expect(sim.node.fix[i], 20);
    }
  }
}

TEST_F(SimStep, TheSensorsAreNotTheTruth)
{
  Sim sim;
  sim.step();
  const Vec3 fix = fromMessage(sim.harness.sent(sim.node.fix[2]).at(0)).position;
  const Vec3 truth = sim.node.plant().uav(2).position;
  EXPECT_GT((fix - truth).norm(), 1e-4);
  EXPECT_LT((fix - truth).norm(), 0.2);
  EXPECT_NE(sim.harness.sent(sim.node.tension[2]).at(0).wrench.force.z, sim.node.plant().tension(2));
}

TEST_F(SimStep, TheLeastTensionIsOfAllStepsAndNotOfThoseThatAreSent)
{
  Sim    sim;
  double least = 1e9;
  int    between = 0;  // how often the least was at a step whose formation is not sent
  for (int k = 0; k < 1000; ++k) {
    for (int i = 0; i < 4; ++i) {
      sim.send(i, hovering);
    }
    sim.step();
    double now = 1e9;
    for (int i = 0; i < 4; ++i) {
      now = std::min(now, sim.node.plant().tension(i));
    }
    least = std::min(least, now);
    for (const auto& message : sim.harness.sent(sim.node.least_tension)) {
      EXPECT_EQ(message.data, least) << k;
      between += least < now;
      least = 1e9;
    }
  }
  EXPECT_GT(between, 10);
}

TEST(SimConfiguration, WhatGoesWrongIsWhatTheFileSays)
{
  const std::string path = (std::filesystem::temp_directory_path() / ("slung_load_sim_" + std::to_string(::getpid()) + ".toml")).string();
  std::ofstream(path) << "include = [\"" << configFile("slung_load_sim.toml") << "\"]\n[effects.push]\nnewtons = [6.0, 8.0, 0.0]\nfrom_s = 1.0\n"
                      << "for_s = 0.5\n[effects.gust]\nmeters_per_s = [0.0, 5.0, 0.0]\nfrom_s = 2.0\nfor_s = 1.0\n"
                      << "[effects.knock]\nnewtons = [0.0, 0.0, -9.0]\nfrom_s = 3.0\nfor_s = 1.0\n"
                      << "[effects.cut]\naircraft = 2\nfrom_s = 5.0\n[effects.dead]\naircraft = 4\nfrom_s = 6.0\n"
                      << "[effects.cell]\nfactor = 0.5\noffset_newtons = -1.0\nfrom_s = 4.0\nfor_s = 2.0\n";
  const Effects effects = [&] {
    hypha::ConfigContext configuration{path};
    return readEffects();
  }();
  std::filesystem::remove(path);
  ASSERT_TRUE(effects.push && effects.gust);
  EXPECT_EQ(effects.push->what, Vec3(6, 8, 0));
  EXPECT_DOUBLE_EQ(effects.push->from, 1.0);
  EXPECT_DOUBLE_EQ(effects.push->until, 1.5);
  EXPECT_EQ(effects.gust->what, Vec3(0, 5, 0));
  EXPECT_DOUBLE_EQ(effects.gust->until, 3.0);
  ASSERT_TRUE(effects.knock && effects.cell);
  EXPECT_EQ(effects.knock->what, Vec3(0, 0, -9));
  EXPECT_DOUBLE_EQ(effects.cell->factor, 0.5);
  EXPECT_DOUBLE_EQ(effects.cell->offset, -1.0);
  EXPECT_DOUBLE_EQ(effects.cell->from, 4.0);
  EXPECT_DOUBLE_EQ(effects.cell->until, 6.0);

  ASSERT_TRUE(effects.cut && effects.dead);
  EXPECT_EQ(effects.cut->aircraft, 1);
  EXPECT_DOUBLE_EQ(effects.cut->from, 5.0);
  EXPECT_EQ(effects.dead->aircraft, 3);

  for (const char* file : {"slung_load_sim.toml", "slung_load_sim_whole.toml"}) {
    hypha::ConfigContext shipped{configFile(file)};
    const Effects        as_is = readEffects();
    EXPECT_FALSE(as_is.push || as_is.gust || as_is.knock || as_is.cell || as_is.cut || as_is.dead) << file;
    EXPECT_EQ(as_is.harsh.stiffer, 1.0) << file;
  }
}

TEST(SimConfiguration, TheHarshWorldIsASwitchAndAPlanSaysHowAllHangsAtFirst)
{
  const std::string path = (std::filesystem::temp_directory_path() / ("slung_load_harsh_" + std::to_string(::getpid()) + ".toml")).string();
  std::ofstream(path) << "include = [\"" << configFile("slung_load_sim_whole.toml") << "\"]\n[effects]\nharsh = true\n";
  {
    hypha::ConfigContext configuration{path};
    EXPECT_EQ(readEffects().harsh.stiffer, harshWorld().stiffer);
    const SlungLoadSim node;
    const State        start = Plan::load(std::string(DATA_DIR) + "/loop_free_plan.csv").state(0);
    EXPECT_LT((part(node.plant().formation(), at::position) - part(start, at::position)).norm(), 1e-6);
    EXPECT_LT((part(node.plant().formation(), at::cable(1)) - part(start, at::cable(1))).norm(), 0.02);
  }
  std::filesystem::remove(path);
}

// --- what may read what

// An aircraft hears of no other; only the one controller of the whole machine hears all. (/load/trail and /tf, which the view makes of the truth, have no reader here either.)
TEST(ParameterFiles, WhoeverFliesReadsNoTruthAndNoOtherAircraft)
{
  const std::regex topic(R"re(topic\s*=\s*"([^"]+)")re");
  int              files = 0;
  for (const auto& entry : std::filesystem::directory_iterator(CONFIG_DIR)) {
    const std::string name = entry.path().stem().string();
    if (name.starts_with("slung_load_sim") || name.starts_with("slung_load_view")) {
      continue;
    }
    ++files;
    std::ifstream     in(entry.path());
    std::stringstream text;
    text << in.rdbuf();
    const std::string all = text.str();
    for (std::sregex_iterator it(all.begin(), all.end(), topic), end; it != end; ++it) {
      const std::string where = (*it)[1];
      EXPECT_FALSE(where.starts_with("/truth")) << name << " " << where;
      if (name.starts_with("uav") && !name.ends_with("_common")) {
        EXPECT_TRUE(where.starts_with("/uav" + name.substr(name.size() - 1) + "/")) << name << " " << where;
      }
    }
  }
  // eight of the aircraft and what they share, the vehicle, the plans, the load, the MPC, the supervisor, the mission; and with one controller: four of the aircraft and
  // what they share, the plans, the controller, the supervisor, the mission; and the grand piano, which has no topics
  EXPECT_EQ(files, 15 + 9 + 1);
}

// Who takes a cell at its word flies into the ground when it lies.
TEST(ParameterFiles, OnlyAnEstimatorThatDoubtsThemReadsTheLoadCells)
{
  int readers = 0;
  for (const auto& entry : std::filesystem::directory_iterator(CONFIG_DIR)) {
    const std::string name = entry.path().stem().string();
    std::ifstream     in(entry.path());
    std::stringstream text;
    text << in.rdbuf();
    if (!name.starts_with("slung_load_sim") && std::regex_search(text.str(), std::regex(R"re("/uav\d/tension")re"))) {
      ++readers;
      EXPECT_TRUE(name.starts_with("uav_estimator") || name.starts_with("uav_onboard") || name == "formation_controller") << name;
    }
  }
  EXPECT_EQ(readers, 4 + 4 + 1);
}

// --- the estimators

/// A plant that hangs still and its sensors, with noise.
struct Hanging
{
  Vehicle vehicle = Vehicle::load(configFile("vehicle.toml"));
  Effects effects{.noise = true, .seed = 4};
  Plant   plant{vehicle, MODEL_FILE, effects};
  Sensors sensors{plant, vehicle, effects};

  Hanging()
  {
    plant.reset(hoverState(vehicle));
  }
  static hypha_msgs::RosTime at(int64_t nanos)
  {
    return hypha::toRosTime(after(nanos));
  }
  template <typename Message>
  static Message stamped(Message message, int64_t nanos)
  {
    message.header.stamp = at(nanos);
    return message;
  }
};

TEST(UavEstimatorStep, EachSampleOfTheImuGivesAnOdometryOnceThereWasAFix)
{
  Hanging              hanging;
  hypha::ConfigContext configuration{configFile("uav_estimator3.toml")};
  UavEstimator         node;
  StepHarness          harness{node};
  const auto           step = [&](int64_t nanos, bool fix) {
    harness.set(node.imu, {Hanging::stamped(toMessage(hanging.sensors.uavImu(2)), nanos)});
    harness.set(node.fix, fix ? std::vector{Hanging::stamped(toMessage(hanging.sensors.fix(2)), nanos)} : std::vector<slung_load_msgs::Fix>{});
    harness.step(node, stepAt(nanos + 300'000));
    return harness.sent(node.odometry);
  };
  EXPECT_TRUE(step(0, false).empty());
  for (int k = 1; k < 500; ++k) {
    const auto sent = step(k * 2'000'000, k % 10 == 1);
    ASSERT_EQ(sent.size(), 1U) << k;
    // of the time of the measurement, not of the step
    EXPECT_NEAR(seconds(sent[0].header.stamp), after(k * 2'000'000).seconds(), 1e-6);
    EXPECT_EQ(sent[0].child_frame_id, "uav3");
    if (k > 250) {
      EXPECT_LT((fromMessage(sent[0]).position - hanging.plant.uav(2).position).norm(), 0.03) << k;
    }
  }
}

TEST(UavEstimatorStep, ItPassesTheTensionOnUnlessTheCellLies)
{
  Hanging              hanging;
  hypha::ConfigContext configuration{configFile("uav_estimator2.toml")};
  UavEstimator         node;
  StepHarness          harness{node};
  // hanging still, the rotors carry the aircraft and what its cable pulls
  const State  hover = hanging.plant.formation();
  const double thrust =
    (hanging.vehicle.uav_mass * Vec3(0, 0, hanging.vehicle.gravity) - part(hover, at::cable(1)) * hover[at::tension(1)]).norm();
  int64_t      k = 0;
  const auto   step = [&](double says, bool counts = true) {
    const int64_t nanos = 2'000'000 * k++;
    harness.set(node.imu, {Hanging::stamped(toMessage(hanging.sensors.uavImu(1)), nanos)});
    harness.set(node.fix, std::vector{Hanging::stamped(toMessage(hanging.sensors.fix(1)), nanos)});
    geometry_msgs::WrenchStamped cell;
    cell.wrench.force.z = says;
    harness.deliver(node.tension, Hanging::stamped(cell, nanos), after(nanos));
    if (counts) {
      slung_load_msgs::RotorSpeeds speeds;
      speeds.speed.fill(hanging.vehicle.speedOf(thrust / 4));
      harness.deliver(node.counted, Hanging::stamped(speeds, nanos), after(nanos));
    }
    harness.step(node, stepAt(nanos));
    return harness.sent(node.pull);
  };
  const double pull = hanging.plant.tension(1);
  for (int n = 0; n < 500; ++n) {
    const auto sent = step(pull);
    ASSERT_EQ(sent.size(), 1U) << n;
    EXPECT_EQ(sent[0].wrench.force.z, pull);
    EXPECT_NEAR(seconds(sent[0].header.stamp), after(2'000'000 * n).seconds(), 1e-6);
  }
  for (int n = 0; n < 50; ++n) {
    step(pull + 8);
  }
  EXPECT_TRUE(step(pull + 8).empty());
  // without the rotors it cannot judge, and what it found before holds
  for (int n = 0; n < 50; ++n) {
    EXPECT_TRUE(step(pull + 8, false).empty());
  }
  for (int n = 0; n < 400; ++n) {
    step(pull);
  }
  for (int n = 0; n < 50; ++n) {
    EXPECT_EQ(step(pull, false).size(), 1U);
  }
}

TEST(UavEstimatorStep, WithoutASoundImuItSaysNothingAndWithoutAFixHowFarOffItMayBe)
{
  Hanging              hanging;
  hypha::ConfigContext configuration{configFile("uav_estimator1.toml")};
  UavEstimator         node;
  StepHarness          harness{node};
  int64_t              k = 0;
  const auto           step = [&](bool sound, bool fixed) {
    const int64_t nanos = 2'000'000 * k++;
    Imu           imu = hanging.sensors.uavImu(0);
    if (!sound) {
      imu.gyro.y() = kNan;
    }
    harness.set(node.imu, {Hanging::stamped(toMessage(imu), nanos)});
    harness.set(node.fix, fixed ? std::vector{Hanging::stamped(toMessage(hanging.sensors.fix(0)), nanos)} : std::vector<slung_load_msgs::Fix>{});
    harness.step(node, stepAt(nanos));
    return harness.sent(node.odometry);
  };
  for (int n = 0; n < 200; ++n) {
    ASSERT_EQ(step(true, n % 10 == 0).size(), 1U);
  }
  const double with = step(true, true).at(0).pose.covariance[0];
  EXPECT_GT(with, 0.0);
  EXPECT_LT(with, 0.03 * 0.03);
  for (int n = 0; n < 20; ++n) {
    EXPECT_TRUE(step(false, false).empty());
  }
  double without = 0;
  for (int n = 0; n < 1500; ++n) {
    for (const auto& message : step(true, false)) {
      without = message.pose.covariance[0];
    }
  }
  EXPECT_GT(without, 25 * with);
}

struct LoadEstimatorStep : ::testing::Test
{
  Hanging              hanging;
  hypha::ConfigContext configuration{configFile("load_estimator.toml")};
  LoadEstimator        node;
  StepHarness          harness{node};
  int64_t              k{0};

  /// One step at 500 Hz; what it sent. Aircraft @p silent says nothing, and @p cell is the load cell of aircraft 1.
  std::vector<slung_load_msgs::FormationState> step(int silent = -1, std::optional<double> cell = {})
  {
    const int64_t nanos = k * 2'000'000;
    for (int i = 0; i < 4; ++i) {
      if (i != silent) {
        harness.deliver(node.odometry[i], Hanging::stamped(toMessage(hanging.plant.uav(i)), nanos), after(nanos));
        geometry_msgs::WrenchStamped pull;
        pull.header.stamp = Hanging::at(nanos);
        pull.wrench.force.z = i == 0 && cell ? *cell : hanging.sensors.tension(i);
        harness.deliver(node.tension[i], pull, after(nanos));
      }
    }
    harness.set(node.imu, {Hanging::stamped(toMessage(hanging.sensors.loadImu()), nanos)});
    std::vector<slung_load_msgs::Ranges> ranges;
    if (k % 10 == 0) {
      ranges.emplace_back();
      ranges[0].header.stamp = Hanging::at(nanos);
      for (int i = 0; i < 4; ++i) {
        ranges[0].range[i] = hanging.sensors.range(i);
      }
    }
    harness.set(node.ranges, ranges);
    harness.step(node, stepAt(nanos));
    ++k;
    return harness.sent(node.formation);
  }
};

TEST_F(LoadEstimatorStep, ItFindsTheLoadAndSaysSoAtHalfTheRateOfTheImu)
{
  size_t                          sent = 0;
  slung_load_msgs::FormationState last;
  for (int n = 0; n < 1000; ++n) {
    for (const auto& message : step()) {
      last = message;
      ++sent;
    }
  }
  EXPECT_NEAR(static_cast<double>(sent), 500, 2);
  const State truth = hanging.plant.formation(), got = fromMessage(last);
  EXPECT_LT((part(got, at::position) - part(truth, at::position)).norm(), 0.02);
  EXPECT_LT(attitude(got).angularDistance(attitude(truth)), 0.02);
  EXPECT_NEAR(last.load_mass, hanging.plant.loadMass(), 0.03);
}

TEST_F(LoadEstimatorStep, WithoutOneOfTheAircraftItSaysNothing)
{
  for (int n = 0; n < 100; ++n) {
    ASSERT_TRUE(step(3).empty());
  }
  for (int n = 0; n < 100; ++n) {
    step();
  }
  EXPECT_EQ(step().size() + step().size(), 1U);
  size_t sent = 0;
  for (int n = 0; n < 200; ++n) {
    sent = n < 150 ? 0 : sent + step(2).size();
    if (n < 150) {
      step(2);
    }
  }
  EXPECT_EQ(sent, 0U);  // silent for over 0.2 s
}

TEST_F(LoadEstimatorStep, ALoadCellThatSaysNothingSensibleIsAsNone)
{
  for (int n = 0; n < 500; ++n) {
    step();
  }
  size_t sent = 0;
  for (int n = 0; n < 500; ++n) {
    for (const auto& message : step(-1, kNan)) {
      EXPECT_LT((fromMessage(message) - hanging.plant.formation()).head<3>().norm(), 0.03);
      ++sent;
    }
  }
  EXPECT_NEAR(static_cast<double>(sent), 60, 20);  // for 0.2 s and a little
  size_t again = 0;
  for (int n = 0; n < 100; ++n) {
    for (const auto& message : step()) {
      EXPECT_LT((fromMessage(message) - hanging.plant.formation()).head<3>().norm(), 0.03);
      ++again;
    }
  }
  EXPECT_GT(again, 45U);
}

// --- the controller of one aircraft

class UavStep : public ::testing::Test
{
protected:
  UavStep()
  {
    plant.reset(hoverState(vehicle));
  }

  /// The trajectory of aircraft 1 that stands still in the hover, from now on.
  slung_load_msgs::HookTrajectory hoverPath() const
  {
    HookTrajectory out{after(0).seconds(), 0.05, {}};
    out.knots.assign(41, hookOf(vehicle, hoverState(vehicle), 0, vehicle.still()));
    return toMessage(out);
  }

  /// One step on the odometry of the aircraft at rest in the hover; what it sent.
  std::vector<slung_load_msgs::RotorSpeeds> step(int64_t nanos = 0)
  {
    nav_msgs::Odometry message = toMessage(plant.uav(0));
    message.header.stamp = hypha::toRosTime(after(nanos));
    if (spoil) {
      message.twist.twist.angular.y = kNan;
    }
    harness.set(node.odometry, {message});
    harness.step(node, stepAt(nanos));
    return harness.sent(node.rotor_speeds);
  }

  void pull(double newtons)
  {
    geometry_msgs::WrenchStamped message;
    message.wrench.force.z = newtons;
    harness.set(node.tension, message);
  }

  /// The thrust that holds the aircraft and its share of the load against gravity and the cable.
  double hoverThrust() const
  {
    return (Vec3(0, 0, vehicle.uav_mass * vehicle.gravity) - hookOf(vehicle, hoverState(vehicle), 0, vehicle.still()).pull).norm();
  }

  void expectHover(const std::vector<slung_load_msgs::RotorSpeeds>& sent) const
  {
    ASSERT_EQ(sent.size(), 1U);
    double thrust = 0;
    for (const double speed : sent[0].speed) {
      EXPECT_NEAR(speed, vehicle.speedOf(hoverThrust() / 4), 0.1 * vehicle.speedOf(hoverThrust() / 4));
      thrust += vehicle.thrustOf(speed);
    }
    EXPECT_NEAR(thrust, hoverThrust(), 0.03 * hoverThrust());
  }

  hypha::ConfigContext configuration{configFile("uav1.toml")};
  Vehicle              vehicle = Vehicle::load(configFile("vehicle.toml"));
  Plant                plant{vehicle, MODEL_FILE};
  Uav                  node;
  StepHarness          harness{node};
  bool                 spoil{false};  ///< the odometry is not finite
};

TEST_F(UavStep, NothingIsSentBeforeATrajectory)
{
  pull(plant.tension(0));
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(step().empty());
  }
}

TEST_F(UavStep, InTheHoverOfItsTrajectoryItSendsTheHoverSpeeds)
{
  pull(plant.tension(0));
  harness.set(node.trajectory, hoverPath());
  expectHover(step());
}

TEST_F(UavStep, WithoutATensionItStillSends)
{
  harness.setNeverArrived(node.tension);
  harness.set(node.trajectory, hoverPath());
  expectHover(step());
}

TEST_F(UavStep, TheLoadCellCounts)
{
  harness.set(node.trajectory, hoverPath());
  pull(plant.tension(0));
  const auto as_planned = step();
  pull(plant.tension(0) + 10);
  const auto harder = step();
  ASSERT_EQ(as_planned.size(), 1U);
  ASSERT_EQ(harder.size(), 1U);
  double difference = 0;
  for (size_t r = 0; r < 4; ++r) {
    difference = std::max(difference, std::abs(harder[0].speed[r] - as_planned[0].speed[r]));
  }
  EXPECT_GT(difference, 5.0);
}

TEST_F(UavStep, ALoadCellThatSaysNothingSensibleIsAsNone)
{
  harness.set(node.trajectory, hoverPath());
  for (const double newtons : {kNan, kInf}) {
    pull(newtons);
    expectHover(step());
  }
}

TEST_F(UavStep, OnAnOdometryThatIsNotFiniteNothingIsSent)
{
  pull(plant.tension(0));
  harness.set(node.trajectory, hoverPath());
  expectHover(step());
  spoil = true;
  EXPECT_TRUE(step().empty());
  spoil = false;
  expectHover(step());
}

// As in the lockstep: the MPC's next one is there before the step at which the one before it begins.
TEST_F(UavStep, ATrajectoryIsFlownThoughTheNextArrivesBeforeItsStart)
{
  pull(plant.tension(0));
  harness.set(node.trajectory, hoverPath());
  const auto hover = step();

  slung_load_msgs::HookTrajectory beside = hoverPath();  // half a metre to the side
  for (auto& p : beside.position) {
    p.y += 0.5;
  }
  beside.header.stamp = hypha::toRosTime(after(50'000'000));
  harness.set(node.trajectory, beside);
  step();

  slung_load_msgs::HookTrajectory following = hoverPath();
  following.header.stamp = hypha::toRosTime(after(100'000'000));
  harness.set(node.trajectory, following);
  const auto sent = step(50'000'000);

  ASSERT_EQ(hover.size(), 1U);
  ASSERT_EQ(sent.size(), 1U);
  double difference = 0;
  for (size_t r = 0; r < 4; ++r) {
    difference = std::max(difference, std::abs(sent[0].speed[r] - hover[0].speed[r]));
  }
  EXPECT_GT(difference, 1.0) << "rad/s: still on the first trajectory";
}

TEST_F(UavStep, AMalformedTrajectoryIsRefusedAndTheLastOneStays)
{
  pull(plant.tension(0));
  harness.set(node.trajectory, hoverPath());
  const auto before = step();
  ASSERT_EQ(before.size(), 1U);

  // a metre beside: flown, it would change the speeds
  slung_load_msgs::HookTrajectory beside = hoverPath();
  for (auto& p : beside.position) {
    p.x += 1.0;
  }
  const auto expectAsBefore = [&](const char* what, const slung_load_msgs::HookTrajectory& message) {
    harness.set(node.trajectory, message);
    const auto sent = step();
    ASSERT_EQ(sent.size(), 1U) << what;
    for (size_t r = 0; r < 4; ++r) {
      EXPECT_NEAR(sent[0].speed[r], before[0].speed[r], 1e-6) << what;
    }
  };
  slung_load_msgs::HookTrajectory message = beside;
  message.step = 0;
  expectAsBefore("step 0", message);
  message = beside;
  message.pull.pop_back();
  expectAsBefore("unequal lists", message);
  message = beside;
  message.position[20].y = kNan;
  expectAsBefore("NaN", message);
}

/// The paths of the MPC stop; its own part of the plan stands half a metre to the side.
TEST_F(UavStep, WithoutTheMpcItFliesWhatIsOrdered)
{
  slung_load_msgs::Maneuver order;
  toMessage(Vec3(-10, 0.5, 5), order.hover);
  pull(plant.tension(0));
  harness.set(node.trajectory, hoverPath());
  harness.set(node.maneuver, order);
  const auto differs = [&](const std::vector<slung_load_msgs::RotorSpeeds>& sent, const std::vector<slung_load_msgs::RotorSpeeds>& other) {
    double difference = 0;
    for (size_t r = 0; r < 4; ++r) {
      difference = std::max(difference, std::abs(sent.at(0).speed[r] - other.at(0).speed[r]));
    }
    return difference;
  };
  const auto hover = step();
  EXPECT_LT(differs(step(400'000'000), hover), 1.0) << "rad/s";
  step(600'000'000);
  EXPECT_GT(differs(step(1'200'000'000), hover), 5.0) << "rad/s: on its way there";
}

// --- what is flown, out of what is ordered

slung_load_msgs::Maneuver order(const std::string& plan, double start, const Vec3& hover = Vec3::Zero())
{
  slung_load_msgs::Maneuver message;
  message.plan = plan;
  message.start = hypha::toRosTime(hypha::Time::fromSeconds(start));
  toMessage(hover, message.hover);
  return message;
}

class OrdersTest : public ::testing::Test
{
protected:
  Vec3 loadAt(double time) const
  {
    return part(orders.plan()->state(time - orders.start()), at::position);
  }

  hypha::ConfigContext configuration{configFile("formation_mpc.toml")};
  Vehicle              vehicle = Vehicle::load(configFile("vehicle.toml"));
  Orders               orders{vehicle};
  Plan                 loop = Plan::load(std::string(DATA_DIR) + "/loop_plan.csv");
  Vec3                 begin = part(loop.state(0), at::position), end = part(loop.state(loop.duration()), at::position);
};

TEST_F(OrdersTest, TheFirstOrderCountsAlsoInTheMiddleOfAPlan)
{
  EXPECT_FALSE(orders.plan());
  EXPECT_TRUE(orders.hear(order("loop", 96), 100));
  EXPECT_LT((loadAt(100) - part(loop.state(4), at::position)).norm(), 1e-6);
  EXPECT_FALSE(orders.hear(order("loop", 96), 100.1)) << "the same again";
}

TEST_F(OrdersTest, APlanThatHasBegunIsFlownToItsEnd)
{
  ASSERT_TRUE(orders.hear(order("", 0, begin), 100));
  ASSERT_TRUE(orders.hear(order("loop", 102.5), 100));
  // as from a mission that starts again
  EXPECT_FALSE(orders.hear(order("", 0, begin), 107));
  EXPECT_FALSE(orders.hear(order("loop", 109.5), 107));
  EXPECT_LT((loadAt(107) - part(loop.state(4.5), at::position)).norm(), 1e-6);
  // and after it nothing that is somewhere else
  const double after = 102.5 + loop.duration() + 0.1;
  EXPECT_FALSE(orders.hear(order("", 0, begin), after));
  EXPECT_FALSE(orders.hear(order("loop", after + 2.5), after));
  EXPECT_LT((loadAt(after) - end).norm(), 1e-6);
  EXPECT_TRUE(orders.hear(order("", 0, end), after));
  EXPECT_LT((loadAt(after) - end).norm(), 1e-6);
}

TEST_F(OrdersTest, APlanThatHasNotBegunCanBeTakenBack)
{
  ASSERT_TRUE(orders.hear(order("loop", 102.5), 100));
  EXPECT_TRUE(orders.hear(order("", 0, begin), 101));
  EXPECT_LT((loadAt(105) - begin).norm(), 1e-6);
  EXPECT_TRUE(orders.hear(order("loop", 107), 104.5));
}

// One that starts in the middle of a loop, when also the mission has started again.
TEST_F(OrdersTest, TheFirstOrderHasToBeWhereTheLoadIs)
{
  const Vec3 here = part(loop.state(5), at::position);
  EXPECT_FALSE(orders.hear(order("", 0, begin), 107.5, here));
  EXPECT_FALSE(orders.plan());
  EXPECT_TRUE(orders.hear(order("loop", 102.5), 107.5, here));
}

TEST_F(OrdersTest, WhatIsNoOrderChangesNothing)
{
  EXPECT_FALSE(orders.hear(order("loop", 1.8e9), 100)) << "in years";
  EXPECT_FALSE(orders.hear(order("no such plan", 102), 100));
  EXPECT_FALSE(orders.hear(order("", 0, {kNan, 0, 5}), 100));
  EXPECT_FALSE(orders.plan());
  ASSERT_TRUE(orders.hear(order("", 0, begin), 100));
  EXPECT_FALSE(orders.hear(order("no such plan", 102), 100));
  EXPECT_LT((loadAt(105) - begin).norm(), 1e-6);
}

/// With hovers as the plans have them.
class OrdersAsPlanned : public ::testing::Test
{
protected:
  hypha::ConfigContext configuration{configFile("formation_controller.toml")};
  Vehicle              vehicle = Vehicle::load(configFile("vehicle.toml"));
  Orders               planned{vehicle, Orders::Hover::as_planned};
  Vec3                 there = part(planned.plans().at("loop").state(0), at::position), beyond = part(planned.plans().at("back").state(0), at::position);
};

TEST_F(OrdersAsPlanned, AHoverIsTheOneBeforeAPlanOrAfterIt)
{
  EXPECT_FALSE(planned.hear(order("", 0, Vec3(1, 2, 3)), 99)) << "no plan begins there";
  ASSERT_TRUE(planned.hear(order("", 0, there), 100));
  EXPECT_EQ(planned.name(), "loop");
  EXPECT_EQ(planned.start(), Orders::kNever);
  EXPECT_FALSE(planned.hear(order("", 0, there), 100.1)) << "the same again";
  EXPECT_LT((planned.plan()->state(101 - planned.start()) - planned.plans().at("loop").state(0)).norm(), 1e-9);

  ASSERT_TRUE(planned.hear(order("loop", 105), 102.5));
  ASSERT_TRUE(planned.hear(order("", 0, there), 104)) << "taken back";
  EXPECT_EQ(planned.start(), Orders::kNever);
  ASSERT_TRUE(planned.hear(order("loop", 108), 105.5));
  EXPECT_EQ(planned.start(), 108);
  EXPECT_FALSE(planned.hear(order("", 0, there), 110)) << "a plan is being flown";
  const double end = 108 + planned.plan()->duration();
  EXPECT_FALSE(planned.hear(order("", 0, beyond), end + 0.1)) << "it hovers there anyway";
  EXPECT_EQ(planned.name(), "loop");
  ASSERT_TRUE(planned.hear(order("back", end + 5), end + 2.5));
  EXPECT_EQ(planned.name(), "back");
}

// --- the supervisor

class SupervisorStep : public ::testing::Test
{
protected:
  hypha::ConfigContext   configuration{configFile("flight_supervisor.toml")};
  Vehicle                vehicle = Vehicle::load(configFile("vehicle.toml"));
  Supervisor             node;
  StepHarness            harness{node};
  int64_t                now{0};
  std::set<std::string>  silent;
  double                 pull{5.6}, variance{1e-4};
  Vec3                   beside{Vec3::Zero()}, wind{Vec3::Zero()};

  /// What it says after @p seconds in which all goes on as set.
  slung_load_msgs::Health after_s(double seconds)
  {
    slung_load_msgs::Health last;
    for (const int64_t end = now + std::llround(seconds * 1e9); now < end; now += 20'000'000) {
      State x = hoverState(vehicle);
      x.head<3>() += beside;
      if (!silent.contains("formation")) {
        const Outside outside{vehicle.load_mass, wind};
        auto message = toMessage(x, outside);
        message.header.stamp = hypha::toRosTime(after(now));
        harness.deliver(node.formation, message, after(now));
      }
      if (!silent.contains("mpc")) {
        harness.deliver(node.step_ms, std_msgs::Float64{}, after(now));
      }
      for (int i = 0; i < kUavs; ++i) {
        const std::string uav = "uav" + std::to_string(i + 1);
        if (!silent.contains(uav)) {
          nav_msgs::Odometry message;
          message.pose.covariance[0] = message.pose.covariance[7] = message.pose.covariance[14] = i == 2 ? variance : 1e-4;
          harness.deliver(node.odometry[i], message, after(now));
        }
        if (!silent.contains("cell" + std::to_string(i + 1))) {
          geometry_msgs::WrenchStamped message;
          message.wrench.force.z = i == 1 ? pull : 5.6;
          harness.deliver(node.tension[i], message, after(now));
        }
      }
      slung_load_msgs::Maneuver order;
      toMessage(Vec3(-10, 0, 5), order.hover);
      harness.deliver(node.maneuver, order, after(now));
      harness.step(node, stepAt(now));
      EXPECT_EQ(harness.sent(node.health).size(), 1U);
      last = harness.sent(node.health).at(0);
      EXPECT_EQ(last.ready, last.reason.empty());
    }
    return last;
  }
};

TEST_F(SupervisorStep, WhenAllIsWellForAWhileItIsReady)
{
  EXPECT_FALSE(after_s(0.5).ready);
  EXPECT_TRUE(after_s(1.0).ready);
}

TEST_F(SupervisorStep, ItNamesWhatFailsAndWaitsForAWhileAfterIt)
{
  ASSERT_TRUE(after_s(2.0).ready);
  const auto expectNamed = [&](const std::string& name, const std::function<void(bool)>& fail) {
    fail(true);
    const auto failed = after_s(0.7);
    EXPECT_FALSE(failed.ready) << name;
    EXPECT_NE(failed.reason.find(name), std::string::npos) << name << ": " << failed.reason;
    fail(false);
    EXPECT_FALSE(after_s(0.5).ready) << name;
    EXPECT_TRUE(after_s(1.0).ready) << name;
  };
  for (const std::string part : {"formation", "mpc", "uav1", "cell4"}) {
    expectNamed(part, [&](bool fails) { fails ? (void)silent.insert(part) : (void)silent.erase(part); });
  }
  expectNamed("cable 2", [&](bool fails) { pull = fails ? 0.1 : 5.6; });
  expectNamed("cable 2", [&](bool fails) { pull = fails ? kNan : 5.6; });
  expectNamed("uav3", [&](bool fails) { variance = fails ? 0.25 : 1e-4; });
  expectNamed("wind", [&](bool fails) { wind = Vec3(0, fails ? 6.0 : 3.0, 0); });
  expectNamed("load", [&](bool fails) { beside = Vec3(0, fails ? 0.8 : 0.0, 0); });
}

TEST_F(SupervisorStep, ACableThatIsSlackForAMomentIsNone)
{
  ASSERT_TRUE(after_s(2.0).ready);
  pull = 0.1;
  EXPECT_TRUE(after_s(0.1).ready);
  pull = 5.6;
  EXPECT_TRUE(after_s(0.3).ready);
}

// --- the MPC

class MpcStep : public ::testing::Test
{
protected:
  struct Node
  {
    Mpc         mpc;
    StepHarness harness{mpc};
    Outside     outside{2.0};  ///< that the formation says

    void formationAt(const State& x, int64_t nanos)
    {
      slung_load_msgs::FormationState message = toMessage(x, std::as_const(outside));
      message.header.stamp = hypha::toRosTime(after(nanos));
      harness.deliver(mpc.formation, message, after(nanos));
    }
    void order(const std::string& plan, int64_t start, const Vec3& hover = {-10, 0, 5})
    {
      slung_load_msgs::Maneuver message;
      message.plan = plan;
      message.start = hypha::toRosTime(after(start));
      toMessage(hover, message.hover);
      harness.set(mpc.maneuver, message);
    }
    void step(int64_t nanos)
    {
      harness.step(mpc, stepAt(nanos));
    }
    size_t sent()
    {
      size_t count = 0;
      for (auto& port : mpc.trajectories) {
        count += harness.sent(port).size();
      }
      return count;
    }
  };

  hypha::ConfigContext configuration{configFile("formation_mpc.toml")};
  Vehicle              vehicle = Vehicle::load(configFile("vehicle.toml"));
};

TEST_F(MpcStep, WithoutAManeuverOrAFormationNothingIsSent)
{
  Node without_maneuver;
  without_maneuver.formationAt(hoverState(vehicle), 0);
  without_maneuver.step(0);
  EXPECT_EQ(without_maneuver.sent(), 0U);

  Node without_formation;
  without_formation.order("", 0);
  without_formation.step(0);
  EXPECT_EQ(without_formation.sent(), 0U);
}

TEST_F(MpcStep, EachAircraftGetsATrajectoryOf41KnotsThatStartsOneStepLater)
{
  Node node;
  node.order("", 0);
  node.formationAt(hoverState(vehicle), 0);
  node.step(0);
  ASSERT_EQ(node.sent(), 4U);
  for (int i = 0; i < kUavs; ++i) {
    const auto& message = node.harness.sent(node.mpc.trajectories[i]).at(0);
    const auto  way = fromMessage(message);
    ASSERT_TRUE(way) << i;
    EXPECT_EQ(way->knots.size(), 41U) << i;
    EXPECT_NEAR(way->start, after(50'000'000).seconds(), 1e-6) << i;
    // its own hook, not another's
    EXPECT_LT((way->knots[0].position - hookOf(vehicle, hoverState(vehicle), i, vehicle.still()).position).norm(), 0.05) << i;
  }
}

TEST_F(MpcStep, AnUnknownPlanNameKeepsTheLast)
{
  const State x = Plan::load(std::string(DATA_DIR) + "/loop_plan.csv").state(0);
  Node        told, left;
  for (Node* node : {&told, &left}) {
    node->order("loop", 0);
    node->formationAt(x, 0);
    node->step(0);
    ASSERT_EQ(node->sent(), 4U);
  }
  told.order("no such plan", 5'000'000'000, {0, 0, 2});
  for (Node* node : {&told, &left}) {
    node->formationAt(x, 50'000'000);
    node->step(50'000'000);
    ASSERT_EQ(node->sent(), 4U);
  }
  for (int i = 0; i < kUavs; ++i) {
    const auto a = fromMessage(told.harness.sent(told.mpc.trajectories[i]).at(0));
    const auto b = fromMessage(left.harness.sent(left.mpc.trajectories[i]).at(0));
    ASSERT_TRUE(a && b);
    for (size_t k = 0; k < a->knots.size(); ++k) {
      EXPECT_LT((a->knots[k].position - b->knots[k].position).norm(), 1e-9) << i << " " << k;
    }
  }
}

// The load moves at 2 m/s: 40 ms of age are 8 cm of way.
TEST_F(MpcStep, TheAgeOfTheMeasurementCounts)
{
  State moving = hoverState(vehicle);
  moving.segment<3>(at::velocity) = Vec3(2, 0, 0);
  Node fresh, aged;
  for (Node* node : {&fresh, &aged}) {
    node->order("", 0);
  }
  fresh.formationAt(moving, 0);
  aged.formationAt(moving, -40'000'000);
  fresh.step(0);
  aged.step(0);
  ASSERT_EQ(fresh.sent(), 4U);
  ASSERT_EQ(aged.sent(), 4U);
  const auto a = fromMessage(fresh.harness.sent(fresh.mpc.trajectories[0]).at(0));
  const auto b = fromMessage(aged.harness.sent(aged.mpc.trajectories[0]).at(0));
  EXPECT_NEAR(b->knots[0].position.x() - a->knots[0].position.x(), 0.08, 0.02);
}

// A load that is heavier needs more pull, if it is to stay.
TEST_F(MpcStep, WhatTheFormationSaysOfTheLoadCounts)
{
  Node as_filed, heavier;
  heavier.outside.load_mass = 2.2;
  double pulls[2] = {0, 0};
  int    n = 0;
  for (Node* node : {&as_filed, &heavier}) {
    node->order("", 0);
    for (int k = 0; k < 10; ++k) {
      node->formationAt(hoverState(vehicle), k * 50'000'000);
      node->step(k * 50'000'000);
    }
    ASSERT_EQ(node->sent(), 4U);
    for (auto& port : node->mpc.trajectories) {
      pulls[n] -= fromMessage(node->harness.sent(port).at(0))->knots[20].pull.z();
    }
    ++n;
  }
  EXPECT_NEAR(pulls[1] - pulls[0], 0.2 * vehicle.gravity, 0.5);
}

TEST_F(MpcStep, WithoutASolutionItDoesNotSayItHasOne)
{
  Node  node;
  State far = hoverState(vehicle);
  far.segment<3>(at::velocity) = Vec3(1e6, 0, 0);
  node.order("", 0);
  node.formationAt(far, 0);
  node.step(0);
  ASSERT_EQ(node.sent(), 0U);
  EXPECT_TRUE(node.harness.sent(node.mpc.step_ms).empty());
}

TEST_F(MpcStep, AStaleFormationSendsNothing)
{
  Node node;
  node.order("", 0);
  node.formationAt(hoverState(vehicle), 0);
  node.step(0);
  ASSERT_EQ(node.sent(), 4U);
  node.step(200'000'000);  // silence_ms = 100
  EXPECT_EQ(node.sent(), 0U);
}

// --- the mission

/// A parameter file: the shipped one of the mission with some root keys replaced.
class MissionFile
{
public:
  explicit MissionFile(const std::string& overrides)
    : path_((std::filesystem::temp_directory_path() / ("slung_load_mission_" + std::to_string(::getpid()) + ".toml")).string())
  {
    std::ofstream(path_) << "include = [\"" << configFile("slung_load_mission.toml") << "\"]\n" << overrides << "\n";
  }
  ~MissionFile()
  {
    std::error_code ignored;
    std::filesystem::remove(path_, ignored);
  }
  const std::string& path() const
  {
    return path_;
  }

private:
  std::string path_;
};

constexpr int64_t kTick = 100'000'000;  // the mission runs at 10 Hz

struct Order
{
  int64_t     at;  ///< of the step that first sent it
  std::string plan;
  double      start;
  Vec3        hover;
};

struct Flown
{
  std::vector<Order> orders;  ///< one for each change
  std::vector<int64_t> done;  ///< the steps that sent done
};

/// Flies @p ticks steps of the mission in the air from tick 0.
Flown flyMission(const std::string& file, int ticks, const std::function<bool(double)>& ready = [](double) { return true; })
{
  hypha::ConfigContext configuration{file};
  Mission              node;
  StepHarness          harness{node};
  std_msgs::Bool       airborne;
  airborne.data = true;
  Flown out;
  for (int k = 0; k < ticks; ++k) {
    harness.set(node.airborne, airborne);
    slung_load_msgs::Health health;
    health.ready = ready(k * 0.1);
    harness.deliver(node.health, health, after(k * kTick));
    harness.step(node, stepAt(k * kTick));
    for (const auto& message : harness.sent(node.done)) {
      EXPECT_TRUE(message.data);
      out.done.push_back(k * kTick);
    }
    EXPECT_EQ(harness.sent(node.maneuver).size(), 1U) << k;
    for (const auto& m : harness.sent(node.maneuver)) {
      const Order order{k * kTick, m.plan, seconds(m.start), fromMessage(m.hover)};
      if (out.orders.empty() || out.orders.back().plan != order.plan || out.orders.back().hover != order.hover) {
        out.orders.push_back(order);
      }
    }
  }
  return out;
}

class MissionStep : public ::testing::Test
{
protected:
  Vehicle vehicle = Vehicle::load(configFile("vehicle.toml"));
  Plan    loop = Plan::load(std::string(DATA_DIR) + "/loop_plan.csv");
  Plan    back = Plan::load(std::string(DATA_DIR) + "/back_plan.csv");

  static Vec3 loadAt(const Plan& plan, double time)
  {
    return part(plan.state(time), at::position);
  }
};

TEST_F(MissionStep, UntilTheAircraftFlyItHoversAtTheStartOfTheFirstPlan)
{
  hypha::ConfigContext configuration{configFile("slung_load_mission.toml")};
  Mission              node;
  StepHarness          harness{node};
  for (int k = 0; k < 100; ++k) {
    if (k == 50) {
      harness.set(node.airborne, std_msgs::Bool{});  // false
    }
    harness.step(node, stepAt(k * kTick));
    ASSERT_EQ(harness.sent(node.maneuver).size(), 1U);
    const auto& order = harness.sent(node.maneuver)[0];
    EXPECT_TRUE(order.plan.empty());
    EXPECT_EQ(fromMessage(order.hover), loadAt(loop, 0));
    EXPECT_TRUE(harness.sent(node.done).empty());
  }
}

TEST_F(MissionStep, TheStepsAreFlownInTheOrderOfTheFileAndAPlanIsAnnouncedAhead)
{
  const double lead = 2.5, hover_s = 3.0;  // as the file has them
  const int    ticks = static_cast<int>((3 * hover_s + 2 * lead + loop.duration() + back.duration()) * 10) + 20;
  const MissionFile file("repeat = false");
  const Flown       flown = flyMission(file.path(), ticks);
  // hover, the loop, hover, the way back, and the hover at the end
  ASSERT_EQ(flown.orders.size(), 5U);
  const auto& o = flown.orders;
  EXPECT_EQ(o[0].plan, "");
  EXPECT_EQ(o[0].hover, loadAt(loop, 0));
  EXPECT_EQ(o[1].plan, "loop");
  EXPECT_EQ(o[2].plan, "");
  EXPECT_EQ(o[3].plan, "back");
  EXPECT_EQ(o[4].plan, "");

  EXPECT_NEAR((o[1].at - o[0].at) * 1e-9, hover_s, 0.15);
  EXPECT_NEAR(o[1].start, after(o[1].at).seconds() + lead, 1e-6);
  EXPECT_NEAR((o[2].at - o[1].at) * 1e-9, lead + loop.duration(), 0.15);
  EXPECT_NEAR((o[3].at - o[2].at) * 1e-9, hover_s, 0.15);
  EXPECT_NEAR(o[3].start, after(o[3].at).seconds() + lead, 1e-6);
  EXPECT_NEAR((o[4].at - o[3].at) * 1e-9, lead + back.duration(), 0.15);

  EXPECT_GT((loadAt(loop, loop.duration()) - loadAt(loop, 0)).norm(), 1.0);  // or the next line says nothing
  EXPECT_LT((o[2].hover - loadAt(loop, loop.duration())).norm(), 1e-9);
  EXPECT_LT((o[4].hover - loadAt(back, back.duration())).norm(), 1e-9);

  ASSERT_EQ(flown.done.size(), 1U);
  EXPECT_EQ(flown.done[0], o[4].at);
}

TEST_F(MissionStep, WithRepeatTheFirstStepFollowsTheLast)
{
  const int   ticks = static_cast<int>((4 * 3.0 + 3 * 2.5 + 2 * loop.duration() + back.duration()) * 10) + 40;
  const Flown flown = flyMission(configFile("slung_load_mission.toml"), ticks);
  EXPECT_TRUE(flown.done.empty());
  ASSERT_GE(flown.orders.size(), 6U);
  EXPECT_EQ(flown.orders[4].plan, "");
  EXPECT_EQ(flown.orders[5].plan, "loop");
}

TEST_F(MissionStep, NoPlanIsBegunWhileTheSupervisorIsNotReady)
{
  const Flown flown = flyMission(configFile("slung_load_mission.toml"), 120, [](double now) { return now > 8; });
  ASSERT_EQ(flown.orders.size(), 2U);
  EXPECT_EQ(flown.orders[1].plan, "loop");
  EXPECT_NEAR(flown.orders[1].at * 1e-9, 8.1, 0.15);
}

TEST_F(MissionStep, APlanThatIsAnnouncedIsTakenBackAndOneThatHasBegunIsNot)
{
  // announced at 3, to start at 5.5
  const Flown before = flyMission(configFile("slung_load_mission.toml"), 90, [](double now) { return now < 4 || now > 6; });
  ASSERT_EQ(before.orders.size(), 4U);
  EXPECT_EQ(before.orders[2].plan, "");
  EXPECT_NEAR(before.orders[2].at * 1e-9, 4.0, 0.15);
  EXPECT_EQ(before.orders[2].hover, loadAt(loop, 0));
  EXPECT_EQ(before.orders[3].plan, "loop");
  EXPECT_NEAR(before.orders[3].at * 1e-9, 6.1, 0.15);

  const Flown after = flyMission(configFile("slung_load_mission.toml"), 300, [](double now) { return now < 7; });
  ASSERT_EQ(after.orders.size(), 3U);  // it is finished, and it hovers where it ends for good
  EXPECT_NEAR((after.orders[2].at - after.orders[1].at) * 1e-9, 2.5 + loop.duration(), 0.15);
  EXPECT_EQ(after.orders[2].hover, loadAt(loop, loop.duration()));
}

// An aircraft that hears of it before the start and one that hears of it after would fly apart.
TEST_F(MissionStep, JustBeforeItsStartAPlanIsNotTakenBack)
{
  const Flown flown = flyMission(configFile("slung_load_mission.toml"), 90, [](double now) { return now < 5.25; });
  ASSERT_EQ(flown.orders.size(), 2U);
  EXPECT_EQ(flown.orders[1].plan, "loop");
}

TEST_F(MissionStep, WithoutASupervisorItOnlyHovers)
{
  hypha::ConfigContext configuration{configFile("slung_load_mission.toml")};
  Mission              node;
  StepHarness          harness{node};
  std_msgs::Bool       airborne;
  airborne.data = true;
  harness.set(node.airborne, airborne);
  for (int k = 0; k < 100; ++k) {
    harness.step(node, stepAt(k * kTick));
    ASSERT_TRUE(harness.sent(node.maneuver).at(0).plan.empty()) << k;
  }
}

TEST_F(MissionStep, AMissionThatIsNoneIsRefused)
{
  for (const char* steps : {
           "steps = [ { plan = \"loop\", hover_s = 1.0 } ]",
           "steps = [ { plan = \"loop\" }, { } ]",
           "steps = [ { plan = \"loop\" }, { plan = \"no such plan\" } ]",
           "steps = [ { hover_s = 1.0 } ]",
           "steps = [ { plan = \"loop\" }, { hover_s = 1.0 }, { plan = \"loop\" } ]",  // 20 m from where it ended
           "repeat = true\nsteps = [ { hover_s = 1.0 }, { plan = \"loop\" } ]",
           "steps = []",
       }) {
    const MissionFile    file(steps);
    hypha::ConfigContext configuration{file.path()};
    EXPECT_THROW(Mission{}, hypha::ConfigError) << steps;
  }
}

// --- the configuration

/// The file without its comments, and all that it includes.
std::string textWithIncludes(const std::filesystem::path& file)
{
  std::ifstream in(file);
  EXPECT_TRUE(in) << file;
  std::string text, line;
  while (std::getline(in, line)) {
    text += line.substr(0, line.find('#')) + '\n';
  }
  std::string       out = text;
  const std::regex  include(R"(include\s*=\s*\[([^\]]*)\])"), name(R"re("([^"]+)")re");
  std::smatch       list;
  if (std::regex_search(text, list, include)) {
    const std::string names = list[1];
    for (std::sregex_iterator it(names.begin(), names.end(), name), end; it != end; ++it) {
      out += textWithIncludes(file.parent_path() / (*it)[1].str());
    }
  }
  return out;
}

TEST(Configuration, NoControllerNamesATopicOfAnotherAircraft)
{
  const std::regex topic(R"(uav([0-9]+)/)");
  for (int n = 1; n <= kUavs; ++n) {
    const std::string text = textWithIncludes(configFile("uav" + std::to_string(n) + ".toml"));
    std::set<int>     named;
    for (std::sregex_iterator it(text.begin(), text.end(), topic), end; it != end; ++it) {
      named.insert(std::stoi((*it)[1]));
    }
    EXPECT_EQ(named, std::set<int>{n}) << "uav" << n << ".toml";
    EXPECT_NE(text.find("tilt_rate"), std::string::npos) << "the include was not followed";
  }
}

}  // namespace
