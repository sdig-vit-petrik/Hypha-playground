// The nodes of the one controller without a bus: hypha::testing::StepHarness runs their step() on what the test delivers. The parameter files are those of config/.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "slung_load/formation_controller.h"
#include "slung_load/plant.h"
#include "slung_load/sensors.h"
#include "slung_load/uav_onboard.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include <unistd.h>

namespace {

using namespace slung_load;
using hypha::testing::StepHarness;

constexpr int64_t kStart = 100'000'000'000, kMs = 1'000'000;  // ns
constexpr double  kNan = std::numeric_limits<double>::quiet_NaN();
const Vec3        kThere{-10, 0, 5};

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

/// Files of this test alone: a plan that only hovers, whose designs take no time, and parameters on top of those of config/.
class Files
{
public:
  Files() : root_(std::filesystem::temp_directory_path() / ("slung_load_whole_" + std::to_string(::getpid())))
  {
    std::filesystem::create_directories(root_);
    std::ifstream loop(std::string(DATA_DIR) + "/loop_free_plan.csv");
    std::string   header, first;
    std::getline(loop, header), std::getline(loop, first);
    std::ofstream(root_ / "still.csv") << header << "\n" << first << "\n" << "1.0" << first.substr(first.find(',')) << "\n";
  }
  ~Files()
  {
    std::error_code ignored;
    std::filesystem::remove_all(root_, ignored);
  }
  std::string with(const std::string& name)
  {
    const auto path = root_ / name;
    std::ofstream(path) << "include = [\"" << configFile(name) << "\"]\ndesign_folder = \"designs\"\n[[plans]]\nname = \"still\"\nfile = \"still.csv\"\n";
    return path.string();
  }

private:
  std::filesystem::path root_;
};

slung_load_msgs::Maneuver hoverThere()
{
  slung_load_msgs::Maneuver order;
  toMessage(kThere, order.hover);
  return order;
}

/// The formation, held still, and its sensors.
struct Held
{
  Vehicle vehicle = Vehicle::load(configFile("vehicle.toml"));
  Effects effects{.noise = true, .seed = 4};
  Plant   plant{vehicle, MODEL_FILE, effects};
  Sensors sensors{plant, vehicle, effects};

  Held()
  {
    plant.reset(Plan::load(std::string(DATA_DIR) + "/loop_free_plan.csv").state(0));
  }
  template <typename Message>
  static Message stamped(Message message, int64_t nanos)
  {
    message.header.stamp = hypha::toRosTime(after(nanos));
    return message;
  }
  static slung_load_msgs::RotorSpeeds speeds(const Rotors& speeds)
  {
    slung_load_msgs::RotorSpeeds message;
    std::ranges::copy(speeds, message.speed.begin());
    return message;
  }
  double thrust(int i)  ///< N, of all its rotors
  {
    double sum = 0;
    for (const double speed : sensors.rotorSpeeds(i)) {
      sum += vehicle.thrustOf(speed);
    }
    return sum;
  }
  geometry_msgs::WrenchStamped cell(int i)
  {
    geometry_msgs::WrenchStamped message;
    message.wrench.force.z = sensors.tension(i);
    return message;
  }
};

double thrust(const slung_load_msgs::RotorSpeeds& message)
{
  const Vehicle vehicle = Vehicle::load(configFile("vehicle.toml"));
  double        sum = 0;
  for (const double speed : message.speed) {
    sum += vehicle.thrustOf(speed);
  }
  return sum;
}

// ------------------------------------------------------------------------------------------- the controller

class FormationControllerStep : public ::testing::Test
{
protected:
  Files                files;
  Held                 held;
  hypha::ConfigContext configuration{files.with("formation_controller.toml")};
  FormationController  node;
  StepHarness          harness{node};
  int64_t              ms{0};
  bool                 heard{true};  ///< the sensors are

  /// One step, every 1 ms: with samples and without, in turn.
  void step()
  {
    const int64_t nanos = ms * kMs;
    harness.deliver(node.maneuver, hoverThere(), after(nanos));
    if (heard && ms % 2 == 0) {
      const auto put = [&](auto& port, const auto& message) { harness.set(port, std::vector{Held::stamped(message, nanos)}); };
      for (int i = 0; i < kUavs; ++i) {
        put(node.imu[i], toMessage(held.sensors.uavImu(i)));
        put(node.tension[i], held.cell(i));
        put(node.counted[i], Held::speeds(held.sensors.rotorSpeeds(i)));
        if (ms % 20 == 0) {
          put(node.fix[i], toMessage(held.sensors.fix(i)));
        }
      }
      if (ms % 20 == 0) {
        slung_load_msgs::Ranges ranges;
        for (int i = 0; i < kUavs; ++i) {
          ranges.range[i] = held.sensors.range(i);
        }
        put(node.ranges, ranges);
      }
      put(node.load_imu, toMessage(held.sensors.loadImu()));
    }
    harness.step(node, stepAt(nanos));
    ++ms;
  }
};

TEST_F(FormationControllerStep, OnceAllHasHungStillForAWhileItCommandsAllFourEveryMillisecond)
{
  for (int k = 0; k < 3000; ++k) {
    step();
    // after a sample the next step is due in 1 ms, and after that one the sample may be a little late
    ASSERT_EQ(harness.deadline(), after(ms * kMs + (ms % 2 == 1 ? 0 : kMs / 2)));
    ASSERT_TRUE(harness.sent(node.commands[0]).empty()) << k;
  }
  size_t formations = 0;
  for (int k = 0; k < 100; ++k) {
    step();
    for (int i = 0; i < kUavs; ++i) {
      const auto& sent = harness.sent(node.commands[i]);
      ASSERT_EQ(sent.size(), 1U) << k;
      EXPECT_NEAR(seconds(sent[0].header.stamp), after(((ms - 1) & ~1) * kMs).seconds(), 1e-6) << "the time of the samples";
      EXPECT_NEAR(thrust(sent[0]), held.thrust(i), 0.1 * held.thrust(i)) << "it hovers";
    }
    EXPECT_EQ(harness.sent(node.step_ms).size(), 1U);
    formations += harness.sent(node.formation).size();
    for (const auto& message : harness.sent(node.formation)) {
      EXPECT_LT((fromMessage(message.pose.position) - kThere).norm(), 0.05);
      EXPECT_NEAR(harness.sent(node.pulls[3]).at(0).wrench.force.z, held.plant.tension(3), 0.5);
    }
  }
  EXPECT_NEAR(static_cast<double>(formations), 25, 1);
}

TEST_F(FormationControllerStep, WhenNothingIsHeardItFallsSilentAndComesBack)
{
  for (int k = 0; k < 3100; ++k) {
    step();
  }
  ASSERT_EQ(harness.sent(node.commands[2]).size(), 1U);
  heard = false;
  for (int k = 0; k < 90; ++k) {
    step();
    EXPECT_EQ(harness.sent(node.commands[2]).size(), 1U) << k;
  }
  for (int k = 0; k < 100; ++k) {
    step();
  }
  EXPECT_TRUE(harness.sent(node.commands[2]).empty());
  heard = true;
  for (int k = 0; k < 10; ++k) {
    step();
  }
  EXPECT_EQ(harness.sent(node.commands[2]).size(), 1U);
}

// ------------------------------------------------------------------------------------------- on board

class UavOnboardStep : public ::testing::Test
{
protected:
  static constexpr int kI = 1;

  Files                files;
  Held                 held;
  hypha::ConfigContext configuration{files.with("uav_onboard2.toml")};
  UavOnboard           node;
  StepHarness          harness{node};
  int64_t              ms{0};

  std::vector<slung_load_msgs::RotorSpeeds> command(double speed)
  {
    harness.set(node.command, {Held::stamped(Held::speeds({speed, speed, speed, speed}), ms * kMs)});
    harness.set(node.imu, std::vector<sensor_msgs::Imu>{});
    harness.step(node, stepAt(ms * kMs));
    return harness.sent(node.rotor_speeds);
  }
  /// The samples of 2 ms.
  std::vector<slung_load_msgs::RotorSpeeds> sense()
  {
    ms += 2;
    const int64_t nanos = ms * kMs;
    harness.deliver(node.maneuver, hoverThere(), after(nanos));
    harness.deliver(node.tension, Held::stamped(held.cell(kI), nanos), after(nanos));
    harness.deliver(node.counted, Held::stamped(Held::speeds(held.sensors.rotorSpeeds(kI)), nanos), after(nanos));
    harness.set(node.fix, ms % 20 == 0 ? std::vector{Held::stamped(toMessage(held.sensors.fix(kI)), nanos)} : std::vector<slung_load_msgs::Fix>{});
    harness.set(node.command, std::vector<slung_load_msgs::RotorSpeeds>{});
    harness.set(node.imu, {Held::stamped(toMessage(held.sensors.uavImu(kI)), nanos)});
    harness.step(node, stepAt(nanos));
    return harness.sent(node.rotor_speeds);
  }
};

TEST_F(UavOnboardStep, ItPassesOnWhatItIsToldAndSaysWhereItIs)
{
  for (int k = 0; k < 500; ++k) {
    ASSERT_TRUE(sense().empty()) << "a flight does not begin alone";
  }
  ASSERT_EQ(harness.sent(node.odometry).size(), 1U);
  EXPECT_EQ(harness.sent(node.odometry)[0].child_frame_id, "uav2");
  EXPECT_EQ(harness.sent(node.pull).size(), 1U);
  for (int k = 0; k < 20; ++k) {
    const auto sent = command(400.0 + k);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].speed[3], 400.0 + k);
    EXPECT_TRUE(sense().empty());
  }
  EXPECT_TRUE(command(kNan).empty());
}

TEST_F(UavOnboardStep, ToldNothingItFliesItsPartOfThePlanUntilItIsToldAgain)
{
  for (int k = 0; k < 500; ++k) {
    sense();
  }
  command(300);
  for (int k = 0; k < 10; ++k) {
    EXPECT_TRUE(sense().empty()) << "20 ms are not yet long";
  }
  const auto alone = sense();
  ASSERT_EQ(alone.size(), 1U);
  EXPECT_NEAR(thrust(alone[0]), held.thrust(kI), 0.1 * held.thrust(kI)) << "it hovers";
  EXPECT_EQ(command(300).size(), 1U);
  EXPECT_TRUE(sense().empty());
}

}  // namespace
