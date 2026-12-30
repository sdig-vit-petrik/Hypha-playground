// The game as it is deployed: the simulator, the tracker, the planner, and an estimator and a controller for each aircraft, each its
// own process, on the bus. This process only watches the truth and what became of each throw.

#include <hypha/hypha.h>

#include "deployment.h"

#include "play_catch/messages.h"

#include <std_msgs/Bool.h>

#include "play_catch_msgs/Score.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <functional>

namespace {

using namespace play_catch;
using namespace hypha::literals;
using deployment::Deployment, deployment::Processes;

class RallyOverTheBus : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_NO_FATAL_FAILURE(deployment::ownBus("play_catch_test"));
    // what is sent on the time of the host is ahead of the game's clock, and the simulator refuses it
    ASSERT_EQ(::setenv("HYPHA_USE_SIM_TIME", "1", 1), 0);
    files.emplace("play_catch_rally", SOURCE_DIR, std::vector<std::string>{"model"});
    node.emplace("play_catch_observer");
    score = node->subscribe<play_catch_msgs::Score>(hypha::Topic{"/kid/score"}, [this](const auto& m) { scores.push_back(*m); });
    for (int i = 0; i < kAircraft; ++i) {
      aircraft.push_back(node->subscribe<nav_msgs::Odometry>(hypha::Topic{"/truth/aircraft" + std::to_string(i + 1) + "/odometry"}, [this](const auto& m) {
        const Vec3 place = slung_load::fromMessage(m->pose.pose.position);
        nearest_to_kid = std::min(nearest_to_kid, (place.head<2>() - setup.kid.at).norm());
        lowest = std::min(lowest, place.z());
        time = slung_load::seconds(m->header.stamp);
      }));
    }
  }

  /// @p planner is the parameter file of the planner.
  void start(const std::string& planner = "catch_planner")
  {
    const auto run = [&](const std::string& name, const std::string& program, bool sim_time) {
      ASSERT_TRUE(processes.start(name, (std::string(BINARY_DIR) + "/" + program).c_str(), files->config(name + ".toml"), files->log(name), sim_time));
      names.push_back(name);
    };
    run("catch_sim", "catch_sim", false);
    run("ball_tracker", "ball_tracker", true);
    run(planner, "catch_planner", true);
    for (int i = 1; i <= kAircraft; ++i) {
      run("aircraft_estimator" + std::to_string(i), "aircraft_estimator", true);
      run("aircraft_controller" + std::to_string(i), "aircraft_controller", true);
    }
  }

  /// Three throws, as fast as the nodes keep up.
  void playThree(const std::string& planner)
  {
    files->replace("catch_sim.toml", "real_time_factor", "# Who", "");
    ASSERT_FALSE(HasFailure());
    ASSERT_NO_FATAL_FAILURE(this->start(planner));
    ASSERT_NO_FATAL_FAILURE(this->playUntil([&] { return scores.size() >= 3; }, std::chrono::seconds(400)));
    int caught = 0, returned = 0;
    for (const auto& one : scores) {
      caught += one.caught;
      returned += one.returned;
      std::printf("caught %d, back %d, crash %d, %.2f m from the chest at %.1f m/s\n", one.caught, one.returned, one.crash, one.miss, one.speed);
    }
    std::printf("%s over the bus: %.0f s of the game; %d of 3 caught, %d back; nearest to the kid %.2f m\n", planner.c_str(), time, caught, returned,
                nearest_to_kid);
    EXPECT_GE(caught, 2);
    EXPECT_GE(returned, 2) << this->logs();
    EXPECT_GE(nearest_to_kid, 2.5);
    EXPECT_GT(lowest, 0.5);
  }

  void playUntil(const std::function<bool()>& over, std::chrono::seconds most)
  {
    const auto began = std::chrono::steady_clock::now();
    while (hypha::ok() && !over()) {
      ASSERT_TRUE(node->runFor(10_ms).ok());
      const std::string ended = processes.ended();
      ASSERT_TRUE(ended.empty()) << ended << " ended\n" << this->logs();
      ASSERT_LT(std::chrono::steady_clock::now() - began, most) << "after " << time << " s of the game\n" << this->logs();
    }
  }

  std::string logs() const
  {
    std::string out;
    for (const std::string& name : names) {
      const std::string text = Deployment::read(files->log(name));
      out += "--- " + name + " ---\n" + text.substr(text.size() > 2000 ? text.size() - 2000 : 0);
    }
    return out;
  }

  const play_catch::Setup                            setup = play_catch::Setup::load(WORLD_FILE);
  std::optional<Deployment>                          files;
  Processes                                          processes;
  std::optional<hypha::Node>                         node;
  std::optional<hypha::Subscriber<play_catch_msgs::Score>> score;
  std::vector<hypha::Subscriber<nav_msgs::Odometry>> aircraft;
  std::vector<std::string>                           names;
  std::vector<play_catch_msgs::Score>                scores;
  double                                             nearest_to_kid{1e9}, lowest{1e9}, time{0};
};

TEST_F(RallyOverTheBus, ThreeThrows)
{
  this->playThree("catch_planner");
}

TEST_F(RallyOverTheBus, ThreeThrowsInOneMotion)
{
  this->playThree("catch_planner_flow");
}

TEST_F(RallyOverTheBus, ThreeStrokes)
{
  ASSERT_EQ(::setenv("PLAY_CATCH_WORLD", "world_peg.toml", 1), 0);
  this->playThree("catch_planner_stroke");
  ASSERT_EQ(::unsetenv("PLAY_CATCH_WORLD"), 0);
}

/// The kid throws when it is told to and not before, and nobody waits for anyone.
TEST_F(RallyOverTheBus, TheButton)
{
  processes.open_loop = true;
  // at half the speed, for the slowest machine
  files->replace("catch_sim.toml", "real_time_factor", "# Who", "real_time_factor = 0.5\n");
  files->replace("catch_sim.toml", "kid_plays_alone", "\n", "kid_plays_alone = false\n");
  ASSERT_FALSE(HasFailure());
  bool       flew = false;
  const auto ball = node->subscribe<play_catch_msgs::BallState>(hypha::Topic{"/ball/state"}, [&](const auto& m) { flew = flew || m->flying; });
  auto       button = node->advertise<std_msgs::Bool>(hypha::Topic{"/throw"});
  ASSERT_NO_FATAL_FAILURE(this->start());
  ASSERT_NO_FATAL_FAILURE(this->playUntil([&] { return time > 6; }, std::chrono::seconds(60)));
  EXPECT_FALSE(flew);
  std_msgs::Bool now;
  now.data = false;
  EXPECT_TRUE(button.publish(now));
  ASSERT_NO_FATAL_FAILURE(this->playUntil([&] { return !scores.empty(); }, std::chrono::seconds(60)));
  EXPECT_TRUE(flew);
  EXPECT_TRUE(scores[0].within_reach);
  EXPECT_TRUE(scores[0].caught);
}

}  // namespace
