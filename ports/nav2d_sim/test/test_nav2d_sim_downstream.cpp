// The plant and a downstream cycle, as two processes: nav2d_sim runs as its own process (the
// executable, with the parameter file of this test) and drives `/clock`; this process is a node
// on simulated time (HYPHA_USE_SIM_TIME) with a cycle that closes the loop: it reads /odom, sends
// the latched map and the command, and counts its own steps. What it shows: the downstream cycle
// is stepped once per step of the clock, with no step skipped or doubled, and a plant and a
// planner, each sending only what the other reads one step later, are a loop that runs.

#include <hypha/hypha.h>

#include "nav2d_sim/nav2d_sim.h"
#include "map_fixture.h"

#include <gtest/gtest.h>

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

extern char** environ;

namespace {

using namespace hypha::literals;

constexpr int64_t kPeriod = 10'000'000;  // period_ms of the parameter file

int64_t nanosOf(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000 + static_cast<int64_t>(stamp.nsecs);
}

/// A planner of 300 steps: drives forward at 0.5 m/s until it has gone 1 m, then stands.
/// A wall at 3.9 m from the origin of the map is what the scan sees.
class Planner final : public hypha::CycleNode
{
  public:
    Planner()
    {
        this->setTrigger(this->odom);
    }

    hypha::Arrivals<nav_msgs::Odometry>    odom{*this, "odom"};
    hypha::Arrivals<sensor_msgs::LaserScan> scan{*this, "scan", hypha::advisory};
    hypha::Output<geometry_msgs::Twist>    cmd_vel{*this, "cmd_vel"};
    hypha::Output<nav_msgs::OccupancyGrid> map{*this, "map", hypha::latched};

    hypha::State step(const hypha::CycleTime& time) override
    {
        this->steps.push_back(time.now.nanos());
        if (!this->mapSent) {
            this->mapSent = true;
            this->map.send(nav2d_sim_test::makeGrid(80, 80, 0.1, -4.0, -4.0, 0.0, [](uint32_t ix, uint32_t iy) -> int8_t {
                return (ix == 0 || iy == 0 || ix == 79 || iy == 79) ? 100 : 0;
            }));
        }
        for (const nav_msgs::Odometry& sample : this->odom.samples()) {
            this->x = sample.pose.pose.position.x;
            this->xAt[nanosOf(sample.header.stamp)] = this->x;
        }
        for (const sensor_msgs::LaserScan& sample : this->scan.samples()) {
            this->scans.push_back(sample);
        }
        geometry_msgs::Twist command;
        command.linear.x = this->x < 1.0 ? 0.5 : 0.0;
        this->cmd_vel.send(command);
        return hypha::ready();
    }

    bool                                 mapSent{false};
    double                               x{0.0};
    std::vector<int64_t>                 steps;
    std::map<int64_t, double>            xAt;
    std::vector<sensor_msgs::LaserScan>  scans;
};

class Nav2dSimDownstream : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->directory = std::filesystem::temp_directory_path() / ("nav2d_sim_downstream_" + std::to_string(::getpid()));
        std::filesystem::create_directories(this->directory);
        // the plant's parameters, the participant is this test's node
        std::ifstream in(NAV2D_SIM_TEST_CONFIG);
        std::stringstream text;
        text << in.rdbuf();
        std::string config = text.str();
        const std::string peer = "participants = [\"nav2d_sim_peer\"]";
        ASSERT_NE(config.find(peer), std::string::npos);
        config.replace(config.find(peer), peer.size(), "participants = [\"nav2d_sim_planner\"]");
        this->plantConfig = (this->directory / "nav2d_sim.toml").string();
        std::ofstream(this->plantConfig) << config;
        this->log = (this->directory / "nav2d_sim.log").string();

        // the plant: its own process, on the bus of this test (HYPHA_DOMAIN is inherited)
        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_addopen(&actions, 1, this->log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        posix_spawn_file_actions_adddup2(&actions, 1, 2);
        char* const argv[] = {const_cast<char*>(NAV2D_SIM_BINARY), const_cast<char*>(this->plantConfig.c_str()), nullptr};
        const int   spawned = posix_spawn(&this->plant, NAV2D_SIM_BINARY, &actions, nullptr, argv, environ);
        posix_spawn_file_actions_destroy(&actions);
        ASSERT_EQ(spawned, 0) << "cannot start " << NAV2D_SIM_BINARY;
    }

    void TearDown() override
    {
        if (this->plant > 0) {
            ::kill(this->plant, SIGTERM);
            int status = 0;
            ::waitpid(this->plant, &status, 0);
        }
        std::error_code ignored;
        if (::testing::Test::HasFailure()) {
            std::ifstream in(this->log);
            std::stringstream text;
            text << in.rdbuf();
            std::fprintf(stderr, "--- nav2d_sim log ---\n%s\n", text.str().c_str());
        }
        std::filesystem::remove_all(this->directory, ignored);
    }

    /// Whether the plant is still running.
    bool plantAlive()
    {
        int status = 0;
        return ::waitpid(this->plant, &status, WNOHANG) == 0;
    }

    std::filesystem::path directory;
    std::string           plantConfig;
    std::string           log;
    pid_t                 plant{0};
};

}  // namespace

TEST_F(Nav2dSimDownstream, ADownstreamCycleStepsOncePerStepOfTheClockAndTheLoopRuns)
{
    // this process follows /clock, as every node of a simulated run does
    ASSERT_EQ(::setenv("HYPHA_USE_SIM_TIME", "1", 1), 0);
    hypha::Node node("nav2d_sim_planner", NAV2D_SIM_PROBE_CONFIG);
    Planner     planner;
    const auto  started = planner.start(node);
    ASSERT_TRUE(started.has_value()) << started.error();

    for (int turn = 0; turn < 2000 && planner.steps.size() < 300; ++turn) {
        ASSERT_TRUE(this->plantAlive()) << "the plant ended";
        ASSERT_TRUE(node.runFor(10_ms).ok());
    }
    ASSERT_GE(planner.steps.size(), 300U) << "the loop did not run";

    // one step of the cycle for each step of the clock: odom comes at every step, from the first
    // one, one period after the start of 0
    for (size_t i = 0; i < planner.steps.size(); ++i) {
        EXPECT_EQ(planner.steps[i], static_cast<int64_t>(i + 1) * kPeriod) << i;
    }

    // the command reached the plant, and it went 1 m (0.5 m/s: 2 s, 200 steps) and no further:
    // a step later than it stopped, within a step of 5 mm. The planner reads x of one step ago.
    EXPECT_NEAR(planner.x, 1.0, 0.0105);
    EXPECT_GT(planner.x, 0.99);

    // the planner's map reached the plant and came back as a scan: wall at x = 3.9, laser 0.5
    // ahead of the base, the beam at 0 degrees is the middle of the five
    ASSERT_FALSE(planner.scans.empty());
    size_t checked = 0;
    for (const sensor_msgs::LaserScan& scan : planner.scans) {
        ASSERT_EQ(scan.ranges.size(), 5U);
        const auto at = planner.xAt.find(nanosOf(scan.header.stamp));
        ASSERT_NE(at, planner.xAt.end()) << "no odom at the stamp of the scan";
        // the scan is of the state of its stamp: the middle of the five beams looks ahead
        const double expected = 3.9 - at->second - 0.5;
        EXPECT_NEAR(scan.ranges[scan.ranges.size() / 2], expected, 0.02) << nanosOf(scan.header.stamp);
        ++checked;
    }
    EXPECT_GT(checked, 10U);
}
