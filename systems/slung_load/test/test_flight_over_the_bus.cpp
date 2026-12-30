// The whole flight as it is deployed: the simulator, the estimators, four controllers, the MPC and the mission, each its own process, on
// the bus in the lockstep of /clock, as fast as they go. Once more with a crash, when nobody waits for anyone. And both with the one controller of the whole machine in the
// place of the MPC, a cable that breaks in its loop. This process only watches the truth and judges the turn, the tension and the error of the load.

#include <hypha/hypha.h>

#include "deployment.h"

#include "slung_load/messages.h"
#include "slung_load/plan.h"

#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>

#include "slung_load_msgs/Maneuver.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <map>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace {

using namespace slung_load;
using namespace hypha::literals;
using deployment::Deployment, deployment::Processes;

int64_t nanosOf(const hypha_msgs::RosTime& stamp)
{
  return static_cast<int64_t>(stamp.secs) * 1'000'000'000 + static_cast<int64_t>(stamp.nsecs);
}

struct Truth
{
  std::map<int64_t, slung_load_msgs::FormationState> formation;  ///< by stamp
  std::array<std::map<int64_t, Vec3>, kUavs>         uavs;
  std::string                                        plan;
  int64_t                                            plan_start{0};
  bool                                               done{false};
  double                                             least_tension{1e9};  ///< of every step from the first on
};

struct Program
{
  std::string name;
  const char* binary;
};

/// What flies, by what files it reads and who decides in it.
struct Stack
{
  std::string          suffix, plan, decides;
  std::vector<Program> programs;  ///< beside the world, the supervisor and the mission; each with the file of its name
};

Stack withMpc()
{
  Stack stack{"", "loop_plan.csv", "formation_mpc", {{"load_estimator", LOAD_ESTIMATOR_BINARY}}};
  for (int i = 1; i <= kUavs; ++i) {
    stack.programs.push_back({"uav_estimator" + std::to_string(i), UAV_ESTIMATOR_BINARY});
    stack.programs.push_back({"uav" + std::to_string(i), UAV_BINARY});
  }
  stack.programs.push_back({"formation_mpc", MPC_BINARY});
  return stack;
}

Stack underOne()
{
  Stack stack{"_whole", "loop_free_plan.csv", "formation_controller", {}};
  for (int i = 1; i <= kUavs; ++i) {
    stack.programs.push_back({"uav_onboard" + std::to_string(i), UAV_ONBOARD_BINARY});
  }
  stack.programs.push_back({"formation_controller", FORMATION_CONTROLLER_BINARY});
  return stack;
}

/// What a flight has to keep to: m, of the load from its plan.
struct Bounds
{
  double rms, worst, end;
  bool   taut{true};
  double turn{5};  ///< degrees, off a whole one: that of the free plan is 366, and an aircraft that is off its place counts
};

/// The loop. If @p killed is a time, from then on after its start without the one that decides; if @p cut is one, from then on after the start of the flight without cable 2.
void flyTheLoop(const Stack& stack, const Bounds& bounds, std::optional<double> killed, std::optional<double> cut = {})
{
  deployment::ownBus("slung_load_test");
  Deployment        files("slung_load_flight", SOURCE_DIR, {"model", "data"});
  Processes         processes;
  const std::string sim = "slung_load_sim" + stack.suffix + ".toml", mission = "slung_load_mission" + stack.suffix + ".toml";
  // as fast as the participants allow
  files.replace("slung_load_sim.toml", "real_time_factor", "# Who", "");
  files.replace("slung_load_mission.toml", "repeat", "\n", "repeat = false\n");
  files.replace("slung_load_mission.toml", "[[steps]]", "[ports.",
                "[[steps]]\nhover_s = 1.0\n\n[[steps]]\nplan = \"loop\"\n\n[[steps]]\nhover_s = 1.0\n\n");
  std::ofstream(files.config("plans_free.toml")) << "[[plans]]\nname = \"loop\"\nfile = \"../data/loop_free_plan.csv\"\n";  // the designs for another take minutes
  if (cut) {
    std::ofstream(files.config(sim), std::ios::app) << "\n[effects.cut]\naircraft = 2\nfrom_s = " << *cut << "\n";
  }
  if (killed) {
    // the lockstep would wait for the one that is gone: nobody is waited for, at half the speed, for the slowest machine
    processes.open_loop = true;
    files.replace("slung_load_sim.toml", "[clock]", "timeout_s", "[clock]\nreal_time_factor = 0.5\nstart_s = 0.0\n");
  }
  ASSERT_FALSE(::testing::Test::HasFailure());

  Truth       truth;
  hypha::Node node("slung_load_observer");
  const auto  formation = node.subscribe<slung_load_msgs::FormationState>(
    hypha::Topic{"/truth/formation"}, [&](const auto& m) { truth.formation[nanosOf(m->header.stamp)] = *m; });
  const auto  least = node.subscribe<std_msgs::Float64>(
    hypha::Topic{"/truth/least_tension"}, [&](const auto& m) { truth.least_tension = std::min(truth.least_tension, m->data); });
  std::vector<hypha::Subscriber<nav_msgs::Odometry>> odometry;
  for (int i = 0; i < kUavs; ++i) {
    odometry.push_back(node.subscribe<nav_msgs::Odometry>(
      hypha::Topic{"/truth/uav" + std::to_string(i + 1) + "/odometry"},
      [&, i](const auto& m) { truth.uavs[i][nanosOf(m->header.stamp)] = fromMessage(m->pose.pose.position); }));
  }
  const auto maneuver = node.subscribe<slung_load_msgs::Maneuver>(hypha::Topic{"/maneuver"}, [&](const auto& m) {
    if (!m->plan.empty()) {
      truth.plan = m->plan;
      truth.plan_start = nanosOf(m->start);
    }
  });
  const auto done = node.subscribe<std_msgs::Bool>(
    hypha::Topic{"/slung_load_mission/done"}, [&](const auto& m) { truth.done = truth.done || m->data; });

  const auto start = [&](const std::string& name, const char* binary, const std::string& config, bool sim_time) {
    return processes.start(name, binary, files.config(config), files.log(name), sim_time);
  };
  const auto began = std::chrono::steady_clock::now();
  ASSERT_TRUE(start("slung_load_sim", SIM_BINARY, sim, false));
  for (const Program& program : stack.programs) {
    ASSERT_TRUE(start(program.name, program.binary, program.name + ".toml", true));
  }
  ASSERT_TRUE(start("flight_supervisor", SUPERVISOR_BINARY, "flight_supervisor" + stack.suffix + ".toml", true));
  ASSERT_TRUE(start("slung_load_mission", MISSION_BINARY, mission, true));

  std::string ended;
  while (hypha::ok() && !truth.done && ended.empty() && std::chrono::steady_clock::now() - began < std::chrono::seconds(400)) {
    ASSERT_TRUE(node.runFor(10_ms).ok());
    ended = processes.ended();
    if (killed && !truth.formation.empty() && truth.plan == "loop" &&
        truth.formation.rbegin()->first > truth.plan_start + static_cast<int64_t>(1e9 * *killed)) {
      processes.kill(stack.decides);
      killed.reset();
    }
  }
  const double host = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  const auto   logs = [&] {
    std::string out;
    std::vector<std::string> names{"slung_load_sim", "flight_supervisor", "slung_load_mission"};
    std::ranges::transform(stack.programs, std::back_inserter(names), &Program::name);
    for (const std::string& name : names) {
      const std::string text = Deployment::read(files.log(name));
      out += "--- " + name + " ---\n" + text.substr(text.size() > 3000 ? text.size() - 3000 : 0);
    }
    return out;
  };
  ASSERT_TRUE(truth.done) << (ended.empty() ? "not done in 400 s" : ended + " ended") << "\n" << logs();
  ASSERT_EQ(truth.plan, "loop") << logs();

  const Plan loop = Plan::load(std::string(SOURCE_DIR) + "/data/" + stack.plan);
  double     squares = 0, worst = 0, last = 0, turn = 0, angle = 0;
  long       errors = 0, angles = 0;
  for (const auto& [stamp, state] : truth.formation) {
    if (stamp < truth.plan_start) {
      continue;
    }
    // from the start of the plan to the end of the mission: the loop and the hover after it
    const Vec3   position = fromMessage(state.pose.position);
    const double error = (position - part(loop.state(1e-9 * (stamp - truth.plan_start)), at::position)).norm();
    squares += error * error;
    worst = std::max(worst, error);
    last = error;
    ++errors;

    Vec3 middle = Vec3::Zero();
    int  seen = 0;
    for (const auto& uav : truth.uavs) {
      if (const auto found = uav.find(stamp); found != uav.end()) {
        middle += found->second / kUavs;
        ++seen;
      }
    }
    if (seen == kUavs) {  // every 10 ms the two rates meet
      const Vec3   down = position - middle;
      const double now = std::atan2(down.x(), -down.z()) * 180 / std::numbers::pi;
      if (angles++ > 0) {
        turn += std::remainder(now - angle, 360.0);
      }
      angle = now;
    }
  }
  ASSERT_GT(errors, 0);
  const double rms = std::sqrt(squares / static_cast<double>(errors));
  const double flown = 1e-9 * static_cast<double>(truth.formation.rbegin()->first - truth.plan_start);
  std::printf("flight over the bus: %.1f s of host time; load %.1f cm RMS, %.1f cm at most, %.1f cm at the end; tension at least %.2f N; turn "
              "%.1f deg; %ld samples of the formation from the start of the loop, %llu lost in all\n",
              host, 100 * rms, 100 * worst, 100 * last, truth.least_tension, turn, errors,
              static_cast<unsigned long long>(formation.missingSequences()));

  EXPECT_FALSE(killed) << stack.decides << " lived to the end";
  // what is judged was seen
  EXPECT_GT(flown, loop.duration());
  EXPECT_GT(static_cast<double>(errors), 0.9 * flown / 0.005);
  EXPECT_GT(static_cast<double>(angles), 0.9 * flown / 0.01);
  EXPECT_NEAR(turn, 360, bounds.turn);
  EXPECT_EQ(truth.least_tension > 0.0, bounds.taut);
  EXPECT_LE(rms, bounds.rms);
  EXPECT_LE(worst, bounds.worst);
  EXPECT_LE(last, bounds.end);
  if (::testing::Test::HasFailure()) {
    std::printf("%s", logs().c_str());
  }
}

TEST(FlightOverTheBus, TheLoop)
{
  flyTheLoop(withMpc(), {0.20, 0.50, 0.50}, std::nullopt);
}

TEST(FlightOverTheBus, TheLoopWithoutAnMpcFromTheTopOn)
{
  flyTheLoop(withMpc(), {0.20, 0.50, 0.50}, 5.5);
}

TEST(FlightOverTheBus, TheLoopUnderOneControllerWhileACableBreaks)
{
  flyTheLoop(underOne(), {0.20, 0.80, 0.05, false, 25}, std::nullopt, 9.0);
}

// Each aircraft then flies its own part of the plan.
TEST(FlightOverTheBus, TheLoopWithoutItsOneControllerFromTheTopOn)
{
  flyTheLoop(underOne(), {0.20, 0.50, 0.10, true, 25}, 5.0);
}

}  // namespace
