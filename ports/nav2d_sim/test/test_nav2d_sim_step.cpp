// The plant's step without a bus: hypha::testing::StepHarness runs Nav2dSim::step() on the map
// and the command the test delivers, and keeps what it sends. The clock driver is not part of
// a step (test_nav2d_sim_bus.cpp has it). The parameter file is test/nav2d_sim_test.toml.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "map_fixture.h"
#include "nav2d_sim/nav2d_sim.h"

#include <gtest/gtest.h>

#include <unistd.h>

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

using hypha::Time;
using nav2d_sim::Nav2dSim;
using nav2d_sim_test::room;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 10'000 * kMilli;  // 10 s: the time of the first step
constexpr int64_t kPeriod = 10 * kMilli;
constexpr double  kPi = 3.14159265358979323846;
constexpr float   kInf = std::numeric_limits<float>::infinity();

/// The time of step number @p index (0 is the first).
hypha::CycleTime stepAt(int index)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(kStart + index * kPeriod);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

geometry_msgs::Twist twist(double linear, double angular)
{
    geometry_msgs::Twist command;
    command.linear.x = linear;
    command.angular.z = angular;
    return command;
}

/// The text of the test's parameter file, to change in a test.
std::string baseConfig()
{
    std::ifstream file(NAV2D_SIM_TEST_CONFIG);
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

/// @p text with the first @p from replaced by @p to; the test fails if there is none.
std::string replaced(std::string text, const std::string& from, const std::string& to)
{
    const size_t at = text.find(from);
    if (at == std::string::npos) {
        throw std::logic_error("the test's parameter file has no '" + from + "'");
    }
    return text.replace(at, from.size(), to);
}

class Nav2dSimStep : public ::testing::Test
{
  protected:
    /// Builds the node on the parameter file @p text and steps nothing.
    void build(const std::string& text)
    {
        this->clear();
        this->directory = std::filesystem::temp_directory_path()
                        / ("nav2d_sim_step_" + std::to_string(::getpid()) + "_" + std::to_string(this->counter++));
        std::filesystem::create_directories(this->directory);
        const std::string path = (this->directory / "parameters.toml").string();
        std::ofstream(path) << text;
        this->configuration = std::make_unique<hypha::ConfigContext>(path);
        this->node = std::make_unique<Nav2dSim>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void SetUp() override
    {
        this->build(baseConfig());
    }

    void TearDown() override
    {
        this->clear();
    }

    void clear()
    {
        this->commanded.reset();
        this->index = 0;
        this->odoms.clear();
        this->truths.clear();
        this->imus.clear();
        this->joints.clear();
        this->scans.clear();
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
        if (!this->directory.empty()) {
            std::error_code ignored;
            std::filesystem::remove_all(this->directory, ignored);
            this->directory.clear();
        }
    }

    /// Gives the node @p grid as the latched map, sent at the first step.
    void deliverMap(const nav_msgs::OccupancyGrid& grid)
    {
        this->harness->deliver(this->node->map, grid, Time::fromNanos(kStart));
    }

    /// A planner that commands @p linear and @p angular at every step from now on.
    void command(double linear, double angular)
    {
        this->commanded = twist(linear, angular);
    }

    /// One command, sent at the first step: no more follow, so it goes silent after silence_ms.
    void commandOnce(double linear, double angular)
    {
        this->harness->deliver(this->node->cmd_vel, twist(linear, angular), Time::fromNanos(kStart));
    }

    /// Runs @p count steps from the next one, keeping every message they send.
    void run(int count)
    {
        for (int i = 0; i < count; ++i) {
            if (this->commanded.has_value()) {
                this->harness->deliver(this->node->cmd_vel, *this->commanded, stepAt(this->index).now);
            }
            this->harness->step(*this->node, stepAt(this->index));
            this->keep(this->odoms, this->node->odom);
            this->keep(this->truths, this->node->ground_truth);
            this->keep(this->imus, this->node->imu);
            this->keep(this->joints, this->node->joint_states);
            this->keep(this->scans, this->node->scan);
            ++this->index;
        }
    }

    template <typename M>
    void keep(std::vector<M>& into, const hypha::Output<M>& port)
    {
        for (const M& message : this->harness->sent(port)) {
            into.push_back(message);
        }
    }

    std::filesystem::path                        directory;
    int                                          counter{0};
    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<Nav2dSim>                    node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
    int                                          index{0};
    std::optional<geometry_msgs::Twist>          commanded;
    std::vector<nav_msgs::Odometry>              odoms, truths;
    std::vector<sensor_msgs::Imu>                imus;
    std::vector<sensor_msgs::JointState>         joints;
    std::vector<sensor_msgs::LaserScan>          scans;
};

}  // namespace

// The first step publishes the state of the robot at once, then each sensor at its own rate:
// the odom at every step, the IMU at every 2nd, the joint states at every 5th, the laser at
// every 4th.
TEST_F(Nav2dSimStep, EachSensorPublishesInTheFirstStepAndThenAtItsRate)
{
    this->deliverMap(room());
    this->run(1);
    EXPECT_EQ(this->odoms.size(), 1U);
    EXPECT_EQ(this->truths.size(), 1U);
    EXPECT_EQ(this->imus.size(), 1U);
    EXPECT_EQ(this->joints.size(), 1U);
    EXPECT_EQ(this->scans.size(), 1U);

    this->run(9);  // ten steps, 100 ms
    EXPECT_EQ(this->odoms.size(), 10U);
    EXPECT_EQ(this->truths.size(), 10U);
    EXPECT_EQ(this->imus.size(), 5U);    // at 0, 20, 40, 60, 80 ms
    EXPECT_EQ(this->joints.size(), 2U);  // at 0 and 50 ms
    EXPECT_EQ(this->scans.size(), 3U);   // at 0, 40, 80 ms
}

TEST_F(Nav2dSimStep, EveryMessageIsStampedWithTheTimeOfItsStep)
{
    this->deliverMap(room());
    this->run(6);
    ASSERT_EQ(this->odoms.size(), 6U);
    for (size_t i = 0; i < this->odoms.size(); ++i) {
        const hypha_msgs::RosTime expected = stepAt(static_cast<int>(i)).stamp;
        EXPECT_EQ(this->odoms[i].header.stamp.secs, expected.secs);
        EXPECT_EQ(this->odoms[i].header.stamp.nsecs, expected.nsecs);
    }
    EXPECT_EQ(this->scans.at(1).header.stamp.nsecs, stepAt(4).stamp.nsecs);
    EXPECT_EQ(this->imus.at(1).header.stamp.nsecs, stepAt(2).stamp.nsecs);
    EXPECT_EQ(this->joints.at(1).header.stamp.nsecs, stepAt(5).stamp.nsecs);
}

TEST_F(Nav2dSimStep, TheFramesAreThoseOfTheParameterFile)
{
    this->deliverMap(room());
    this->run(1);
    EXPECT_EQ(this->odoms[0].header.frame_id, "odom");
    EXPECT_EQ(this->odoms[0].child_frame_id, "base_link");
    EXPECT_EQ(this->truths[0].header.frame_id, "map");
    EXPECT_EQ(this->truths[0].child_frame_id, "base_link");
    EXPECT_EQ(this->imus[0].header.frame_id, "imu_link");
    EXPECT_EQ(this->scans[0].header.frame_id, "laser");
}

TEST_F(Nav2dSimStep, TheRobotDrivesWhereItIsCommandedAndTheOdometryAgrees)
{
    this->deliverMap(room());
    this->command(0.5, 0.0);
    this->run(100);  // one second at 0.5 m/s
    const nav_msgs::Odometry& truth = this->truths.back();
    const nav_msgs::Odometry& odom = this->odoms.back();
    EXPECT_NEAR(truth.pose.pose.position.x, 0.5, 1e-9);
    EXPECT_NEAR(truth.pose.pose.position.y, 0.0, 1e-9);
    EXPECT_NEAR(odom.pose.pose.position.x, 0.5, 1e-9);
    EXPECT_NEAR(odom.twist.twist.linear.x, 0.5, 1e-12);
    EXPECT_NEAR(odom.twist.twist.angular.z, 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(odom.pose.pose.orientation.w, 1.0);
    EXPECT_DOUBLE_EQ(odom.pose.pose.orientation.z, 0.0);
}

TEST_F(Nav2dSimStep, TheOdomFrameStartsWhereTheRobotStartsAndTheMapFrameDoesNot)
{
    this->build(replaced(baseConfig(), "x = 0.0\ny = 0.0\nyaw = 0.0", "x = 3.0\ny = -2.0\nyaw = 1.5707963267948966"));
    this->deliverMap(room());
    this->command(0.5, 0.0);
    this->run(100);
    // it started facing +y at (3, -2): one second ahead is (3, -1.5) in the map, (0.5, 0) in odom
    EXPECT_NEAR(this->truths.back().pose.pose.position.x, 3.0, 1e-9);
    EXPECT_NEAR(this->truths.back().pose.pose.position.y, -1.5, 1e-9);
    EXPECT_NEAR(this->odoms.back().pose.pose.position.x, 0.5, 1e-9);
    EXPECT_NEAR(this->odoms.back().pose.pose.position.y, 0.0, 1e-9);
    EXPECT_NEAR(this->truths.back().pose.pose.orientation.z, std::sin(kPi / 4.0), 1e-12);
    EXPECT_NEAR(this->odoms.back().pose.pose.orientation.z, 0.0, 1e-12);
}

TEST_F(Nav2dSimStep, ACommandThatWentSilentStopsTheRobot)
{
    this->deliverMap(room());
    this->commandOnce(0.5, 0.0);  // sent at the first step; silence_ms is 500
    this->run(51);            // up to 500 ms after it: still obeyed
    EXPECT_NEAR(this->odoms.back().twist.twist.linear.x, 0.5, 1e-12);
    this->run(1);             // 510 ms: stale
    EXPECT_NEAR(this->odoms.back().twist.twist.linear.x, 0.0, 1e-12);
    const double stopped = this->truths.back().pose.pose.position.x;
    this->run(10);
    EXPECT_DOUBLE_EQ(this->truths.back().pose.pose.position.x, stopped);
    EXPECT_NEAR(stopped, 0.5 * 0.51, 1e-9);  // 51 steps moved, the 52nd did not
}

TEST_F(Nav2dSimStep, WithoutAnyCommandTheRobotStandsStill)
{
    this->deliverMap(room());
    this->run(10);
    EXPECT_DOUBLE_EQ(this->truths.back().pose.pose.position.x, 0.0);
    EXPECT_DOUBLE_EQ(this->odoms.back().twist.twist.linear.x, 0.0);
}

TEST_F(Nav2dSimStep, ACommandThatIsNoNumberIsNoCommand)
{
    this->deliverMap(room());
    this->command(std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity());
    this->run(10);
    EXPECT_DOUBLE_EQ(this->truths.back().pose.pose.position.x, 0.0);
    EXPECT_FALSE(std::isnan(this->odoms.back().pose.pose.orientation.w));
}

// The laser is 0.5 m ahead of the center of the base, which is at the origin of a room whose
// wall is 9.9 m away on every side: the beams of -90, -45, 0, 45 and 90 degrees.
TEST_F(Nav2dSimStep, TheScanIsARayCastOfTheMapFromTheLaser)
{
    this->deliverMap(room());
    this->run(1);
    ASSERT_EQ(this->scans.size(), 1U);
    const sensor_msgs::LaserScan& scan = this->scans[0];
    ASSERT_EQ(scan.ranges.size(), 5U);
    EXPECT_NEAR(scan.angle_min, -kPi / 2.0, 1e-6);
    EXPECT_NEAR(scan.angle_max, kPi / 2.0, 1e-6);
    EXPECT_NEAR(scan.angle_increment, kPi / 4.0, 1e-6);
    EXPECT_FLOAT_EQ(scan.time_increment, 0.0F);
    EXPECT_FLOAT_EQ(scan.scan_time, 0.04F);   // 25 Hz
    EXPECT_FLOAT_EQ(scan.range_min, 0.1F);
    EXPECT_FLOAT_EQ(scan.range_max, 8.0F);
    EXPECT_TRUE(scan.intensities.empty());
    // beyond 8 m the wall is out of range: no return
    for (const float range : scan.ranges) {
        EXPECT_EQ(range, kInf);
    }
}

TEST_F(Nav2dSimStep, TheScanSeesAWallInRange)
{
    // the base 6 m from the east wall (x = 9.9): the forward beam is 9.9 - 6 - 0.5 = 3.4 m
    this->build(replaced(baseConfig(), "x = 0.0\ny = 0.0\nyaw = 0.0", "x = 6.0\ny = 0.0\nyaw = 0.0"));
    this->deliverMap(room());
    this->run(1);
    const sensor_msgs::LaserScan& scan = this->scans.at(0);
    EXPECT_NEAR(scan.ranges[2], 3.4, 1e-5);                       // 0 degrees
    EXPECT_NEAR(scan.ranges[1], 3.4 / std::cos(kPi / 4.0), 1e-5);  // -45 degrees, on the east wall
    EXPECT_NEAR(scan.ranges[3], 3.4 / std::cos(kPi / 4.0), 1e-5);  // +45
    EXPECT_EQ(scan.ranges[0], kInf);                               // -90: the south wall is 9.9 away
    EXPECT_EQ(scan.ranges[4], kInf);
}

TEST_F(Nav2dSimStep, TheMountingOfTheLaserTurnsItsBeams)
{
    // the laser turned to the left: its 0 degree beam looks along +y, 4 m from the north wall;
    // the laser is 0.5 m ahead of the base
    this->build(replaced(
        replaced(baseConfig(), "x = 0.0\ny = 0.0\nyaw = 0.0", "x = 0.0\ny = 5.9\nyaw = 0.0"),
        "yaw = 0.0\nangle_min", "yaw = 1.5707963267948966\nangle_min"));
    this->deliverMap(room());
    this->run(1);
    EXPECT_NEAR(this->scans.at(0).ranges[2], 9.9 - 5.9, 1e-5);
}

// REP 117: a wall nearer than range_min is -inf, and nothing in range is +inf.
TEST_F(Nav2dSimStep, AWallNearerThanTheMinimumRangeIsMinusInfinity)
{
    // the laser at the center of the base, which is 0.25 m from the east wall (its disk of
    // 0.2 m does not touch it), with a minimum range of 0.3 m
    this->build(replaced(
        replaced(replaced(baseConfig(), "x = 0.0\ny = 0.0\nyaw = 0.0", "x = 9.65\ny = 0.0\nyaw = 0.0"),
                 "[laser]\nx = 0.5", "[laser]\nx = 0.0"),
        "range_min = 0.1", "range_min = 0.3"));
    this->deliverMap(room());
    this->run(1);
    const sensor_msgs::LaserScan& scan = this->scans.at(0);
    EXPECT_EQ(scan.ranges[2], -kInf);   // the wall ahead, 0.25 m
    EXPECT_EQ(scan.ranges[0], kInf);    // the beam to the right: no wall within 8 m
}

TEST_F(Nav2dSimStep, TheScanFollowsTheRobot)
{
    this->build(replaced(baseConfig(), "x = 0.0\ny = 0.0\nyaw = 0.0", "x = 6.0\ny = 0.0\nyaw = 0.0"));
    this->deliverMap(room());
    this->command(1.0, 0.0);
    this->run(41);  // the scans of steps 0, 4, .. 40: each is the robot 10 ms further on, after its step
    ASSERT_EQ(this->scans.size(), 11U);
    EXPECT_NEAR(this->scans[0].ranges[2], 3.4 - 0.01, 1e-5);
    EXPECT_NEAR(this->scans[1].ranges[2], 3.4 - 0.05, 1e-5);
    EXPECT_NEAR(this->scans[10].ranges[2], 3.4 - 0.41, 1e-5);
}

TEST_F(Nav2dSimStep, WithoutAMapThereIsNoScanAndNothingToHit)
{
    this->command(1.0, 0.0);
    this->run(100);
    EXPECT_TRUE(this->scans.empty());
    EXPECT_EQ(this->odoms.size(), 100U);
    EXPECT_NEAR(this->truths.back().pose.pose.position.x, 1.0, 1e-9);
    EXPECT_EQ(this->node->gridMap(), nullptr);
}

TEST_F(Nav2dSimStep, TheScanStartsWhenTheMapArrives)
{
    this->run(8);
    EXPECT_TRUE(this->scans.empty());
    this->deliverMap(room());
    this->run(4);  // the laser's tick is at step 8 (every 4th): the map is fresh in the next step
    EXPECT_FALSE(this->scans.empty());
    EXPECT_NE(this->node->gridMap(), nullptr);
}

TEST_F(Nav2dSimStep, ANewMapReplacesTheOldOne)
{
    this->deliverMap(room());
    this->run(1);
    EXPECT_EQ(this->scans.back().ranges[2], kInf);  // 9.4 m away: beyond 8 m
    // a room of 8 m: the wall is 3.9 m from the center, 3.4 m from the laser
    this->deliverMap(nav2d_sim_test::makeGrid(80, 80, 0.1, -4.0, -4.0, 0.0, [](uint32_t ix, uint32_t iy) -> int8_t {
        return (ix == 0 || iy == 0 || ix == 79 || iy == 79) ? 100 : 0;
    }));
    this->run(4);
    EXPECT_NEAR(this->scans.back().ranges[2], 3.9 - 0.5, 1e-5);
}

TEST_F(Nav2dSimStep, AMapThatIsNoMapIsRefusedAndTheOldOneStays)
{
    this->deliverMap(room());
    this->run(1);
    nav_msgs::OccupancyGrid broken = room();
    broken.data.resize(10);
    this->deliverMap(broken);
    ASSERT_NO_THROW(this->run(1));
    EXPECT_NE(this->node->gridMap(), nullptr);
    EXPECT_EQ(this->node->gridMap()->width(), 200);
}

TEST_F(Nav2dSimStep, TheRobotStopsAgainstAWall)
{
    this->build(replaced(baseConfig(), "max_linear_velocity = 1.0", "max_linear_velocity = 2.0"));
    this->deliverMap(room());
    this->command(2.0, 0.0);
    this->run(600);  // 6 s at 2 m/s would be 12 m: the wall is 9.9 m away, the base's radius 0.2 m
    const double x = this->truths.back().pose.pose.position.x;
    EXPECT_LE(x, 9.9 - 0.2 + 1e-6);
    EXPECT_GE(x, 9.9 - 0.2 - 0.021);  // within one step of 2 cm
    EXPECT_DOUBLE_EQ(this->odoms.back().twist.twist.linear.x, 0.0);
    EXPECT_TRUE(this->node->robot().collided());
    // the laser, 0.5 m ahead of the base, is beyond the edge of the map: it sees nothing
    for (const float range : this->scans.back().ranges) {
        EXPECT_EQ(range, kInf);
    }
}

TEST_F(Nav2dSimStep, TheImuFeelsTheMotionOfTheBase)
{
    this->deliverMap(room());
    this->command(0.5, 1.0);
    this->run(100);
    const sensor_msgs::Imu& imu = this->imus.back();
    // the heading: the pose of the base in the map frame, a turn of 1 rad
    EXPECT_NEAR(2.0 * std::atan2(imu.orientation.z, imu.orientation.w), 1.0 - 0.0, 0.02);
    EXPECT_NEAR(imu.angular_velocity.z, 1.0, 1e-12);
    EXPECT_NEAR(imu.linear_acceleration.x, 0.0, 1e-9);      // constant speed
    EXPECT_NEAR(imu.linear_acceleration.y, 0.5 * 1.0, 1e-12);  // v * w, to the left
    EXPECT_NEAR(imu.linear_acceleration.z, 9.80665, 1e-12);
    // the first step felt the change of the speed from rest: 0.5 m/s in 10 ms
    EXPECT_NEAR(this->imus.front().linear_acceleration.x, 50.0, 1e-9);
}

TEST_F(Nav2dSimStep, TheJointStatesAreTheWheels)
{
    this->deliverMap(room());
    this->command(0.5, 0.0);
    this->run(6);
    ASSERT_EQ(this->joints.size(), 2U);
    const sensor_msgs::JointState& joints = this->joints.back();   // the step at 50 ms
    ASSERT_EQ(joints.name.size(), 2U);
    EXPECT_EQ(joints.name[0], "left_wheel");
    EXPECT_EQ(joints.name[1], "right_wheel");
    // v / r = 10 rad/s on both wheels, for 6 steps of 10 ms: the sixth is at 50 ms
    EXPECT_NEAR(joints.velocity[0], 10.0, 1e-12);
    EXPECT_NEAR(joints.velocity[1], 10.0, 1e-12);
    EXPECT_NEAR(joints.position[0], 10.0 * 0.06, 1e-12);
    EXPECT_NEAR(joints.position[1], 10.0 * 0.06, 1e-12);
    EXPECT_TRUE(joints.effort.empty());
}

TEST_F(Nav2dSimStep, TheCovariancesAreThoseOfTheParameterFile)
{
    this->deliverMap(room());
    this->run(1);
    const auto& pose = this->odoms[0].pose.covariance;
    const auto& twist = this->odoms[0].twist.covariance;
    for (size_t i = 0; i < 6; ++i) {
        EXPECT_DOUBLE_EQ(pose[i * 7], 0.1 * static_cast<double>(i + 1));
        EXPECT_DOUBLE_EQ(twist[i * 7], 0.7 + 0.1 * static_cast<double>(i));
    }
    EXPECT_DOUBLE_EQ(pose[1], 0.0);  // off the diagonal
    EXPECT_DOUBLE_EQ(this->imus[0].orientation_covariance[0], 0.01);
    EXPECT_DOUBLE_EQ(this->imus[0].orientation_covariance[8], 0.03);
    EXPECT_DOUBLE_EQ(this->imus[0].angular_velocity_covariance[4], 0.05);
    EXPECT_DOUBLE_EQ(this->imus[0].linear_acceleration_covariance[8], 0.09);
    // the truth carries none
    EXPECT_DOUBLE_EQ(this->truths[0].pose.covariance[0], 0.0);
}

TEST_F(Nav2dSimStep, TheGroundTruthIsOptional)
{
    // a parameter file without the table: the port is disabled and the harness keeps nothing
    this->build(replaced(baseConfig(), "[ports.outputs.ground_truth]\ntopic = \"/ground_truth\"\n", ""));
    this->deliverMap(room());
    this->run(3);
    EXPECT_FALSE(this->node->ground_truth.enabled());
    EXPECT_TRUE(this->truths.empty());
    EXPECT_EQ(this->odoms.size(), 3U);
}

TEST_F(Nav2dSimStep, TheSameCommandsGiveTheSameOutputs)
{
    // no random number anywhere: two runs are one run, bit for bit
    auto run = [this] {
        this->build(baseConfig());
        this->odoms.clear();
        this->scans.clear();
        this->index = 0;
        this->deliverMap(room());
        this->command(0.7, 0.4);
        this->run(300);
        return std::make_pair(this->odoms, this->scans);
    };
    const auto first = run();
    const auto second = run();
    ASSERT_EQ(first.first.size(), second.first.size());
    for (size_t i = 0; i < first.first.size(); ++i) {
        EXPECT_EQ(first.first[i].pose.pose.position.x, second.first[i].pose.pose.position.x);
        EXPECT_EQ(first.first[i].pose.pose.position.y, second.first[i].pose.pose.position.y);
        EXPECT_EQ(first.first[i].pose.pose.orientation.z, second.first[i].pose.pose.orientation.z);
    }
    ASSERT_EQ(first.second.size(), second.second.size());
    for (size_t i = 0; i < first.second.size(); ++i) {
        EXPECT_EQ(first.second[i].ranges, second.second[i].ranges);
    }
}

// A parameter file that cannot give a plant is refused at construction.
TEST_F(Nav2dSimStep, ASensorFasterThanTheStepIsRefused)
{
    EXPECT_THROW(this->build(replaced(baseConfig(), "rate_hz = 25.0", "rate_hz = 200.0")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "rate_hz = 100.0", "rate_hz = 101.0")), hypha::ConfigError);
    EXPECT_NO_THROW(this->build(replaced(baseConfig(), "rate_hz = 100.0", "rate_hz = 100.0")));
}

TEST_F(Nav2dSimStep, AClockWithNoParticipantIsRefused)
{
    EXPECT_THROW(this->build(replaced(baseConfig(), "participants = [\"nav2d_sim_peer\"]", "participants = []")), hypha::ConfigError);
}

TEST_F(Nav2dSimStep, ParametersOutOfRangeAreRefused)
{
    EXPECT_THROW(this->build(replaced(baseConfig(), "wheel_radius = 0.05", "wheel_radius = 0.0")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "max_linear_acceleration = 0.0", "max_linear_acceleration = -1.0")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "beams = 5", "beams = 1")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "angle_max = 1.5707963267948966", "angle_max = -2.0")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "range_min = 0.1", "range_min = 9.0")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "occupied_threshold = 65", "occupied_threshold = 0")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "period_ms = 10", "period_ms = 0")), hypha::ConfigError);
    EXPECT_THROW(this->build(replaced(baseConfig(), "pose_covariance_diagonal = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]", "pose_covariance_diagonal = [0.1]")), hypha::ConfigError);
}

// The parameter file of config/ is the one a deployment starts from: it must give a plant.
TEST_F(Nav2dSimStep, TheShippedParameterFileGivesAPlant)
{
    this->clear();
    this->configuration = std::make_unique<hypha::ConfigContext>(NAV2D_SIM_SHIPPED_CONFIG);
    EXPECT_NO_THROW(this->node = std::make_unique<Nav2dSim>());
}
