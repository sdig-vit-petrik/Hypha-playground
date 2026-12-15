// The plant on the bus, with the clock it drives: Nav2dSim runs in this process as the
// clock-driving cycle of the parameter file test/nav2d_sim_test.toml, a participant answers its
// `/clock`, the latched map and the commands come from publishers of the test, and subscribers
// read the plant's outputs. Under simulated time: the steps run when the participant has
// answered, as fast as it does, and the outputs carry the time of the step.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "clock_peer.h"
#include "map_fixture.h"
#include "nav2d_sim/nav2d_sim.h"

#include <gtest/gtest.h>

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace hypha::literals;
using nav2d_sim::Nav2dSim;
using nav2d_sim_test::ClockPeer;

constexpr int64_t kPeriod = 10'000'000;  // period_ms of the parameter file
constexpr double  kEps = 1e-9;

/// The nanoseconds of a stamp.
int64_t nanosOf(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000 + static_cast<int64_t>(stamp.nsecs);
}

template <typename M>
struct Collect
{
    std::vector<M>* received;

    void operator()(const typename hypha::testing::Subscriber<M>::ConstPtr& message) const
    {
        this->received->push_back(*message);
    }
};

/// What a run of the plant produced.
struct Outputs
{
    std::vector<nav_msgs::Odometry>      odom;
    std::vector<nav_msgs::Odometry>      truth;
    std::vector<sensor_msgs::LaserScan>  scan;
    std::vector<sensor_msgs::Imu>        imu;
    std::vector<sensor_msgs::JointState> joints;
};

class Nav2dSimBus : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        static_cast<void>(hypha::disableSimTime());
        this->node.emplace("nav2d_sim_bus", NAV2D_SIM_TEST_CONFIG);
    }

    void TearDown() override
    {
        this->teardown();
        this->node.reset();
        static_cast<void>(hypha::disableSimTime());
    }

    void teardown()
    {
        this->subscribers.clear();
        this->command.reset();
        this->map_pub.reset();
        this->sim.reset();
        this->peer.reset();
    }

    /// Starts the plant with its participant and the subscribers of its outputs.
    void start()
    {
        // the planner: a command at each clock value of the run, as a node that follows /clock sends
        this->peer = std::make_unique<ClockPeer>("nav2d_sim_peer", [this](int64_t) {
            if (this->commanded && this->command.has_value()) {
                geometry_msgs::Twist twist;
                twist.linear.x = this->linear;
                twist.angular.z = this->angular;
                static_cast<void>(this->command->publish(twist));
            }
        });
        ASSERT_TRUE(this->peer->subscribed());
        this->sim = std::make_unique<Nav2dSim>();
        this->subscribe<nav_msgs::Odometry>("/odom", this->outputs.odom);
        this->subscribe<nav_msgs::Odometry>("/ground_truth", this->outputs.truth);
        this->subscribe<sensor_msgs::LaserScan>("/scan", this->outputs.scan);
        this->subscribe<sensor_msgs::Imu>("/imu", this->outputs.imu);
        this->subscribe<sensor_msgs::JointState>("/joint_states", this->outputs.joints);
        this->command.emplace(hypha::testing::Bus().advertise<geometry_msgs::Twist>(hypha::Topic{"/cmd_vel"}));
        if (!this->map_pub.has_value()) {
            this->map_pub.emplace(hypha::testing::Bus().advertise<nav_msgs::OccupancyGrid>(hypha::Topic{"/map"}, hypha::latched));
        }
        const auto started = this->sim->start();
        ASSERT_TRUE(started.has_value()) << started.error();
    }

    template <typename M>
    void subscribe(const std::string& topic, std::vector<M>& into)
    {
        this->subscribers.push_back(std::make_shared<hypha::testing::Subscriber<M>>(
            hypha::testing::Bus().subscribe<M>(hypha::Topic{topic}, Collect<M>{&into})));
    }

    /// Runs the node until the plant has stepped @p steps times (at most about 20 s of host time).
    void runSteps(size_t steps)
    {
        for (int turn = 0; turn < 2000 && this->peer->clocks().size() <= steps; ++turn) {
            ASSERT_TRUE(this->node->runFor(10_ms).ok());
        }
        ASSERT_GT(this->peer->clocks().size(), steps) << "the clock did not advance";
    }

    void drive(double linear, double angular)
    {
        this->linear = linear;
        this->angular = angular;
        this->commanded = true;
    }

    std::optional<hypha::testing::Bus>                               node;
    std::unique_ptr<ClockPeer>                               peer;
    std::unique_ptr<Nav2dSim>                                sim;
    Outputs                                                  outputs;
    std::vector<std::shared_ptr<void>>                       subscribers;
    std::optional<hypha::testing::Publisher<geometry_msgs::Twist>>    command;
    std::optional<hypha::testing::Publisher<nav_msgs::OccupancyGrid>> map_pub;
    bool                                                     commanded{false};
    double                                                   linear{0.0};
    double                                                   angular{0.0};
};

}  // namespace

// The start value is the start barrier, with no step; each step is one period later, and
// `/clock` goes out after the step's outputs (replay-flow-control.md 4.5).
TEST_F(Nav2dSimBus, TheClockStartsAtTheStartValueAndStepsByThePeriod)
{
    this->start();
    this->runSteps(30);
    const std::vector<int64_t>& clocks = this->peer->clocks();
    ASSERT_GE(clocks.size(), 31U);
    EXPECT_EQ(clocks[0], 0);  // start_s of the parameter file
    for (size_t i = 0; i < clocks.size(); ++i) {
        EXPECT_EQ(clocks[i], static_cast<int64_t>(i) * kPeriod) << i;
    }
}

TEST_F(Nav2dSimBus, EachStepPublishesTheStateOfItsInstant)
{
    this->start();
    this->runSteps(30);
    // the odom is at every step, stamped with the clock of the step, the first at start + period
    ASSERT_GE(this->outputs.odom.size(), 20U);
    for (size_t i = 0; i < this->outputs.odom.size(); ++i) {
        EXPECT_EQ(nanosOf(this->outputs.odom[i].header.stamp), static_cast<int64_t>(i + 1) * kPeriod) << i;
    }
    // the IMU every second step, the joint states every fifth, and nothing before the first step
    ASSERT_GE(this->outputs.imu.size(), 5U);
    EXPECT_EQ(nanosOf(this->outputs.imu[0].header.stamp), 1 * kPeriod);
    EXPECT_EQ(nanosOf(this->outputs.imu[1].header.stamp), 3 * kPeriod);
    ASSERT_GE(this->outputs.joints.size(), 2U);
    EXPECT_EQ(nanosOf(this->outputs.joints[1].header.stamp), 6 * kPeriod);
}

// The command a participant sent for D is read by the step at D + period: a robot commanded
// at the start has moved one step after the first.
TEST_F(Nav2dSimBus, ARobotDrivesInLockstepWithItsCommand)
{
    this->start();
    this->drive(0.5, 0.0);
    this->runSteps(100);
    ASSERT_FALSE(this->outputs.truth.empty());
    // whichever step the last message is of, the robot has moved 0.5 m/s of the time of its stamp
    for (const nav_msgs::Odometry& truth : this->outputs.truth) {
        const double seconds = static_cast<double>(nanosOf(truth.header.stamp)) / 1e9;
        EXPECT_NEAR(truth.pose.pose.position.x, 0.5 * seconds, kEps) << seconds;
        EXPECT_NEAR(truth.pose.pose.position.y, 0.0, kEps);
    }
    EXPECT_GE(nanosOf(this->outputs.truth.back().header.stamp), 900'000'000);
}

// The map is the latched /map of map_server: the plant gets it whether it was sent before or
// after the start, and the scan is the ray cast of that map from the pose of the robot at the
// time of the scan.
TEST_F(Nav2dSimBus, TheScanIsTheLatchedMapSeenFromTheRobot)
{
    this->start();
    static_cast<void>(this->map_pub->publish(nav2d_sim_test::room()));
    this->runSteps(60);
    ASSERT_FALSE(this->outputs.scan.empty());
    const sensor_msgs::LaserScan& scan = this->outputs.scan.back();
    ASSERT_EQ(scan.ranges.size(), 5U);
    // the robot stands at the origin: the wall at 9.9 m is beyond the 8 m of the laser
    for (const float range : scan.ranges) {
        EXPECT_EQ(range, std::numeric_limits<float>::infinity());
    }
    // a nearer wall in a new map: the laser, 0.5 m ahead of the base, sees it at 3.9 - 0.5
    const auto near = nav2d_sim_test::makeGrid(80, 80, 0.1, -4.0, -4.0, 0.0, [](uint32_t ix, uint32_t iy) -> int8_t {
        return (ix == 0 || iy == 0 || ix == 79 || iy == 79) ? 100 : 0;
    });
    static_cast<void>(this->map_pub->publish(near));
    const size_t before = this->outputs.scan.size();
    this->runSteps(this->peer->clocks().size() + 20);
    ASSERT_GT(this->outputs.scan.size(), before);
    EXPECT_NEAR(this->outputs.scan.back().ranges[2], 3.9 - 0.5, 1e-5);
}

// There is no scan, and no wall to hit, until the map comes; the plant runs without it.
TEST_F(Nav2dSimBus, WithoutAMapThereIsNoScanUntilItArrives)
{
    this->start();
    this->drive(0.5, 0.0);
    this->runSteps(40);
    EXPECT_TRUE(this->outputs.scan.empty());
    EXPECT_FALSE(this->outputs.odom.empty());
    EXPECT_EQ(this->sim->gridMap(), nullptr);
    static_cast<void>(this->map_pub->publish(nav2d_sim_test::room()));
    this->runSteps(this->peer->clocks().size() + 20);
    EXPECT_FALSE(this->outputs.scan.empty());
    EXPECT_NE(this->sim->gridMap(), nullptr);
}

// A live run: with a real_time_factor of 1 the clock is paced to the wall clock, a step each
// 10 ms of host time, where the unpaced run of the other tests does thousands in a second.
TEST_F(Nav2dSimBus, ARealTimeFactorPacesTheClockToTheWallClock)
{
    std::ifstream in(NAV2D_SIM_TEST_CONFIG);
    std::stringstream text;
    text << in.rdbuf();
    std::string config = text.str();
    const std::string anchor = "timeout_s = 5.0";
    ASSERT_NE(config.find(anchor), std::string::npos);
    config.replace(config.find(anchor), anchor.size(), anchor + "\nreal_time_factor = 1.0");
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / ("nav2d_sim_paced_" + std::to_string(::getpid()) + ".toml");
    std::ofstream(path) << config;

    this->node.reset();
    this->node.emplace("nav2d_sim_bus", path.string());
    this->start();
    const auto begin = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - begin < std::chrono::milliseconds(600)) {
        ASSERT_TRUE(this->node->runFor(10_ms).ok());
    }
    const size_t steps = this->peer->clocks().size() - 1;  // the start value is no step
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
    // 60 steps in 600 ms at most (it cannot run ahead of the wall clock); the barrier of the start
    // takes some, and a loaded host some more: the unpaced run of the other tests does thousands
    EXPECT_GE(steps, 15U);
    EXPECT_LE(steps, 62U);
}

TEST_F(Nav2dSimBus, TwoRunsOfTheSameCommandsAreOneRun)
{
    auto run = [this] {
        this->outputs = {};
        this->commanded = false;
        this->start();
        static_cast<void>(this->map_pub->publish(nav2d_sim_test::room()));
        this->drive(0.7, 0.4);
        this->runSteps(200);
        Outputs result = this->outputs;
        this->teardown();
        static_cast<void>(hypha::disableSimTime());
        return result;
    };
    const Outputs first = run();
    const Outputs second = run();
    ASSERT_GE(first.truth.size(), 100U);
    const size_t common = std::min(first.truth.size(), second.truth.size());
    for (size_t i = 0; i < common; ++i) {
        EXPECT_EQ(nanosOf(first.truth[i].header.stamp), nanosOf(second.truth[i].header.stamp)) << i;
        EXPECT_EQ(first.truth[i].pose.pose.position.x, second.truth[i].pose.pose.position.x) << i;
        EXPECT_EQ(first.truth[i].pose.pose.position.y, second.truth[i].pose.pose.position.y) << i;
        EXPECT_EQ(first.odom[i].pose.pose.orientation.z, second.odom[i].pose.pose.orientation.z) << i;
    }
}
