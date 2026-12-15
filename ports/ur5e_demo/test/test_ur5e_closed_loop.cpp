// The arm in a closed loop, as two processes: ur5e_sim runs as its own process (the executable,
// with the parameter file of config/) and drives `/clock` at 1 kHz; this process is a node on
// simulated time (HYPHA_USE_SIM_TIME) running the real controller: KDL and Ruckig, one step for
// each step of the clock. What it shows: the controller is stepped once per step of the clock, with
// no step skipped or doubled; and what it plans, MuJoCo's arm does: the tool of the simulated arm
// is at each waypoint, to the millimetre, when the arm has stood there.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "parameter_file.h"
#include "ur5e_demo/ur5e_control.h"

#include <gtest/gtest.h>

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <expected>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

extern char** environ;

namespace {

using namespace hypha::literals;

int64_t nanosOf(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000 + static_cast<int64_t>(stamp.nsecs);
}

struct Collect
{
    std::vector<geometry_msgs::PoseStamped>* poses;

    void operator()(const hypha::testing::Subscriber<geometry_msgs::PoseStamped>::ConstPtr& message) const
    {
        this->poses->push_back(*message);
    }
};

struct CollectCommands
{
    std::vector<int64_t>* stamps;

    void operator()(const hypha::testing::Subscriber<sensor_msgs::JointState>::ConstPtr& message) const
    {
        this->stamps->push_back(nanosOf(message->header.stamp));
    }
};

class Ur5eClosedLoop : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        // the plant: its own process, on the bus of this test (HYPHA_DOMAIN is inherited). The
        // controller is its only participant; the clock is paced a thousand times faster than the
        // wall clock, which at 1 kHz is as fast as the participants allow
        this->plantConfig = std::make_unique<ur5e_test::ParameterFile>(
            UR5E_SIM_CONFIG, "[clock]\nparticipants = [\"ur5e_control\"]\nreal_time_factor = 1000.0\n");
        this->log = this->plantConfig->path() + ".log";
        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_addopen(&actions, 1, this->log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        posix_spawn_file_actions_adddup2(&actions, 1, 2);
        char* const argv[] = {const_cast<char*>(UR5E_SIM_BINARY), const_cast<char*>(this->plantConfig->path().c_str()), nullptr};
        const int   spawned = posix_spawn(&this->plant, UR5E_SIM_BINARY, &actions, nullptr, argv, environ);
        posix_spawn_file_actions_destroy(&actions);
        ASSERT_EQ(spawned, 0) << "cannot start " << UR5E_SIM_BINARY;
    }

    void TearDown() override
    {
        if (this->plant > 0) {
            ::kill(this->plant, SIGTERM);
            int status = 0;
            ::waitpid(this->plant, &status, 0);
        }
        if (::testing::Test::HasFailure()) {
            std::ifstream in(this->log);
            std::stringstream text;
            text << in.rdbuf();
            std::fprintf(stderr, "--- ur5e_sim log ---\n%s\n", text.str().c_str());
        }
        std::remove(this->log.c_str());
    }

    bool plantAlive()
    {
        int status = 0;
        return ::waitpid(this->plant, &status, WNOHANG) == 0;
    }

    std::unique_ptr<ur5e_test::ParameterFile> plantConfig;
    std::string                               log;
    pid_t                                     plant{0};
};

}  // namespace

TEST_F(Ur5eClosedLoop, TheControllerStepsOncePerClockStepAndTheSimulatedToolReachesEachWaypoint)
{
    ASSERT_EQ(::setenv("HYPHA_USE_SIM_TIME", "1", 1), 0);
    hypha::testing::Bus node("ur5e_control", UR5E_CONTROL_CONFIG);
    ur5e_demo::Ur5eControl control;

    // what the arm really did (MuJoCo's own forward kinematics), what the controller aimed at, and
    // when the controller sent its commands
    std::vector<geometry_msgs::PoseStamped> tool;
    std::vector<geometry_msgs::PoseStamped> targets;
    std::vector<int64_t>                    commands;
    auto toolSubscriber = hypha::testing::Bus().subscribe<geometry_msgs::PoseStamped>(hypha::Topic{"/tcp_pose"}, Collect{&tool});
    auto targetSubscriber = hypha::testing::Bus().subscribe<geometry_msgs::PoseStamped>(hypha::Topic{"/target_pose"}, Collect{&targets});
    auto commandSubscriber = hypha::testing::Bus().subscribe<sensor_msgs::JointState>(hypha::Topic{"/joint_command"}, CollectCommands{&commands});
    const auto started = control.start();
    ASSERT_TRUE(started.has_value()) << started.error();

    const auto begin = std::chrono::steady_clock::now();
    for (int turn = 0; turn < 6000 && control.visits() < 4; ++turn) {
        ASSERT_TRUE(this->plantAlive()) << "the plant ended";
        ASSERT_TRUE(node.runFor(10_ms).ok());
    }
    const double host = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    ASSERT_GE(control.visits(), 4U) << "the loop did not run";
    ASSERT_GT(commands.size(), 3000U);
    std::printf("ur5e closed loop: %zu steps of 1 ms in %.1f s of host time (%.0f steps/s)\n", commands.size(), host,
                static_cast<double>(commands.size()) / host);

    // one step of the controller for each step of the clock: no step skipped, none doubled
    for (size_t i = 1; i < commands.size(); ++i) {
        ASSERT_EQ(commands[i] - commands[i - 1], 1'000'000) << "command " << i;
    }
    // and the cycle's own counters say so: no period missed, no step failed, no send refused
    const std::expected<hypha::CycleHealth, hypha::Status> health = control.health();
    ASSERT_TRUE(health.has_value()) << health.error().name();
    EXPECT_GE(health->iterations, commands.size());
    EXPECT_EQ(health->missed_periods, 0U);
    EXPECT_EQ(health->callback_failures, 0U);
    EXPECT_EQ(health->output_failures, 0U);

    // The arm stood at waypoint k until the next target was sent: the simulated tool is there, to
    // 3 mm. The servos of the model are PD with a time constant of kd / kp = 0.2 s, so after the 0.5 s
    // that the arm stands a few per cent of the lag of the last of its motion is still to go.
    ASSERT_GE(targets.size(), 4U);
    for (size_t k = 0; k + 1 < targets.size() && k < 3; ++k) {
        const int64_t dwellEnd = nanosOf(targets[k + 1].header.stamp) - 2'000'000;
        const geometry_msgs::PoseStamped* reached = nullptr;
        for (const geometry_msgs::PoseStamped& pose : tool) {
            if (nanosOf(pose.header.stamp) <= dwellEnd) {
                reached = &pose;
            }
        }
        ASSERT_NE(reached, nullptr);
        const geometry_msgs::Point& want = targets[k].pose.position;
        const geometry_msgs::Point& got = reached->pose.position;
        EXPECT_NEAR(got.x, want.x, 3e-3) << "waypoint " << k;
        EXPECT_NEAR(got.y, want.y, 3e-3) << "waypoint " << k;
        EXPECT_NEAR(got.z, want.z, 3e-3) << "waypoint " << k;
        EXPECT_GT(std::abs(reached->pose.orientation.x), 0.999) << "the tool points down at waypoint " << k;
    }
}
