// The whole flight as it is deployed: the simulator, the estimators, four controllers, the MPC and the mission, each its own process, on
// the bus in the lockstep of /clock, as fast as they go. Once more with a crash, when nobody waits for anyone. This process only watches the truth and judges the turn, the tension
// and the error of the load.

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

/// The loop, and if @p killed is a time, from then on after its start without the MPC.
void flyTheLoop(std::optional<double> killed)
{
  deployment::ownBus("slung_load_test");
  Deployment files("slung_load_flight", SOURCE_DIR, {"model", "data"});
  Processes  processes;
  // as fast as the participants allow
  files.replace("slung_load_sim.toml", "real_time_factor", "# Who", "");
  files.replace("slung_load_mission.toml", "repeat", "\n", "repeat = false\n");
  files.replace("slung_load_mission.toml", "[[steps]]", "[ports.",
                "[[steps]]\nhover_s = 1.0\n\n[[steps]]\nplan = \"loop\"\n\n[[steps]]\nhover_s = 1.0\n\n");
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
  ASSERT_TRUE(start("slung_load_sim", SIM_BINARY, "slung_load_sim.toml", false));
  ASSERT_TRUE(start("load_estimator", LOAD_ESTIMATOR_BINARY, "load_estimator.toml", true));
  for (int i = 1; i <= kUavs; ++i) {
    const std::string name = "uav" + std::to_string(i), estimator = "uav_estimator" + std::to_string(i);
    ASSERT_TRUE(start(estimator, UAV_ESTIMATOR_BINARY, estimator + ".toml", true));
    ASSERT_TRUE(start(name, UAV_BINARY, name + ".toml", true));
  }
  ASSERT_TRUE(start("formation_mpc", MPC_BINARY, "formation_mpc.toml", true));
  ASSERT_TRUE(start("flight_supervisor", SUPERVISOR_BINARY, "flight_supervisor.toml", true));
  ASSERT_TRUE(start("slung_load_mission", MISSION_BINARY, "slung_load_mission.toml", true));

  std::string ended;
  while (hypha::ok() && !truth.done && ended.empty() && std::chrono::steady_clock::now() - began < std::chrono::seconds(400)) {
    ASSERT_TRUE(node.runFor(10_ms).ok());
    ended = processes.ended();
    if (killed && !truth.formation.empty() && truth.plan == "loop" &&
        truth.formation.rbegin()->first > truth.plan_start + static_cast<int64_t>(1e9 * *killed)) {
      processes.kill("formation_mpc");
      killed.reset();
    }
  }
  const double host = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  const auto   logs = [&] {
    std::string out;
    for (const char* name : {"slung_load_sim", "uav_estimator1", "load_estimator", "uav1", "formation_mpc", "flight_supervisor", "slung_load_mission"}) {
      const std::string text = Deployment::read(files.log(name));
      out += std::string("--- ") + name + " ---\n" + text.substr(text.size() > 3000 ? text.size() - 3000 : 0);
    }
    return out;
  };
  ASSERT_TRUE(truth.done) << (ended.empty() ? "not done in 400 s" : ended + " ended") << "\n" << logs();
  ASSERT_EQ(truth.plan, "loop") << logs();

  const Plan loop = Plan::load(std::string(SOURCE_DIR) + "/data/loop_plan.csv");
  double     squares = 0, worst = 0, turn = 0, angle = 0;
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
  std::printf("flight over the bus: %.1f s of host time; load %.1f cm RMS, %.1f cm at most; tension at least %.2f N; turn "
              "%.1f deg; %ld samples of the formation from the start of the loop, %llu lost in all\n",
              host, 100 * rms, 100 * worst, truth.least_tension, turn, errors,
              static_cast<unsigned long long>(formation.missingSequences()));

  EXPECT_FALSE(killed) << "the MPC lived to the end";
  // what is judged was seen
  EXPECT_GT(flown, loop.duration());
  EXPECT_GT(static_cast<double>(errors), 0.9 * flown / 0.005);
  EXPECT_GT(static_cast<double>(angles), 0.9 * flown / 0.01);
  EXPECT_NEAR(turn, 360, 5);
  EXPECT_GT(truth.least_tension, 0.0);
  EXPECT_LE(rms, 0.20);
  EXPECT_LE(worst, 0.50);
  if (::testing::Test::HasFailure()) {
    std::printf("%s", logs().c_str());
  }
}

TEST(FlightOverTheBus, TheLoop)
{
  flyTheLoop(std::nullopt);
}

TEST(FlightOverTheBus, TheLoopWithoutAnMpcFromTheTopOn)
{
  flyTheLoop(5.5);
}

}  // namespace
