// The differential-drive model against motion that can be done by hand.

#include "nav2d_sim/diff_drive.h"

#include "map_fixture.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace {

using namespace nav2d_sim;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.01;

DiffDriveParams params()
{
    return {
        .wheel_radius = 0.05,
        .wheel_separation = 0.3,
        .collision_radius = 0.2,
        .max_linear_velocity = 1.0,
        .max_angular_velocity = 2.0,
        .max_linear_acceleration = 0.0,
        .max_angular_acceleration = 0.0,
        .odom_linear_scale = 1.0,
        .odom_angular_scale = 1.0,
    };
}

void run(DiffDrive& robot, const Command& command, double seconds, const GridMap* map = nullptr)
{
    const int steps = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < steps; ++i) {
        robot.step(command, kDt, map);
    }
}

}  // namespace

TEST(DiffDrive, StraightAheadMovesAlongTheHeading)
{
    DiffDrive robot(params(), {1.0, 2.0, kPi / 2.0});
    run(robot, {0.5, 0.0}, 2.0);
    EXPECT_NEAR(robot.pose().x, 1.0, 1e-9);
    EXPECT_NEAR(robot.pose().y, 3.0, 1e-9);
    EXPECT_NEAR(robot.pose().yaw, kPi / 2.0, 1e-12);
    EXPECT_DOUBLE_EQ(robot.linearVelocity(), 0.5);
    EXPECT_DOUBLE_EQ(robot.angularVelocity(), 0.0);
}

TEST(DiffDrive, TurningInPlaceOnlyTurns)
{
    DiffDrive robot(params(), {1.0, 2.0, 0.0});
    run(robot, {0.0, 1.0}, kPi / 2.0);  // 1 rad/s for a quarter turn: 157 steps of 10 ms
    EXPECT_NEAR(robot.pose().x, 1.0, 1e-12);
    EXPECT_NEAR(robot.pose().y, 2.0, 1e-12);
    EXPECT_NEAR(robot.pose().yaw, 157.0 * 0.01, 1e-9);
}

TEST(DiffDrive, ACircleHasTheRadiusOfVOverW)
{
    // v = 0.5, w = 1: a circle of 0.5 m, a full turn in 2 pi s; after a quarter, x = r, y = r
    DiffDrive robot(params(), {0.0, 0.0, 0.0});
    const int quarter = static_cast<int>(std::lround(kPi / 2.0 / kDt));
    for (int i = 0; i < quarter; ++i) {
        robot.step({0.5, 1.0}, kDt, nullptr);
    }
    const double yaw = quarter * kDt;
    EXPECT_NEAR(robot.pose().x, 0.5 * std::sin(yaw), 1e-12);
    EXPECT_NEAR(robot.pose().y, 0.5 * (1.0 - std::cos(yaw)), 1e-12);
    EXPECT_NEAR(robot.pose().yaw, yaw, 1e-12);
    // the circle is closed by the exact arc of every step, not drifting off it
    const double radius = std::hypot(robot.pose().x, robot.pose().y - 0.5);
    EXPECT_NEAR(radius, 0.5, 1e-12);
}

TEST(DiffDrive, TheYawStaysInOnePeriod)
{
    DiffDrive robot(params(), {0.0, 0.0, 0.0});
    run(robot, {0.0, 2.0}, 10.0);  // 20 rad
    EXPECT_LE(robot.pose().yaw, kPi);
    EXPECT_GT(robot.pose().yaw, -kPi);
    EXPECT_NEAR(std::sin(robot.pose().yaw), std::sin(20.0), 1e-9);
    EXPECT_NEAR(std::cos(robot.pose().yaw), std::cos(20.0), 1e-9);
}

TEST(DiffDrive, TheCommandIsClamped)
{
    DiffDrive robot(params(), {});
    robot.step({100.0, -100.0}, kDt, nullptr);
    EXPECT_DOUBLE_EQ(robot.linearVelocity(), 1.0);
    EXPECT_DOUBLE_EQ(robot.angularVelocity(), -2.0);
}

TEST(DiffDrive, ACommandThatIsNoNumberAsksForNothing)
{
    DiffDrive robot(params(), {});
    robot.step({0.5, 0.5}, kDt, nullptr);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    robot.step({nan, nan}, kDt, nullptr);
    EXPECT_DOUBLE_EQ(robot.linearVelocity(), 0.0);
    EXPECT_DOUBLE_EQ(robot.angularVelocity(), 0.0);
    // an infinite command is no number either: it does not mean "as fast as possible"
    robot.step({0.5, 0.0}, kDt, nullptr);
    robot.step({std::numeric_limits<double>::infinity(), 0.0}, kDt, nullptr);
    EXPECT_DOUBLE_EQ(robot.linearVelocity(), 0.0);
}

TEST(DiffDrive, TheVelocityFollowsTheCommandWithinTheAcceleration)
{
    DiffDriveParams p = params();
    p.max_linear_acceleration = 2.0;    // 0.02 m/s per step
    p.max_angular_acceleration = 4.0;   // 0.04 rad/s per step
    DiffDrive robot(p, {});
    robot.step({1.0, 1.0}, kDt, nullptr);
    EXPECT_NEAR(robot.linearVelocity(), 0.02, 1e-12);
    EXPECT_NEAR(robot.angularVelocity(), 0.04, 1e-12);
    EXPECT_NEAR(robot.linearAcceleration(), 2.0, 1e-9);
    run(robot, {1.0, 1.0}, 0.49);   // 50 steps in all: v = 1.0
    EXPECT_NEAR(robot.linearVelocity(), 1.0, 1e-9);
    run(robot, {1.0, 1.0}, 1.0);
    EXPECT_NEAR(robot.linearVelocity(), 1.0, 1e-12);   // it does not overshoot
    EXPECT_NEAR(robot.linearAcceleration(), 0.0, 1e-9);
    // and slows within the same limit
    robot.step({0.0, 1.0}, kDt, nullptr);
    EXPECT_NEAR(robot.linearVelocity(), 0.98, 1e-12);
    EXPECT_NEAR(robot.linearAcceleration(), -2.0, 1e-9);
}

TEST(DiffDrive, TheWheelsTurnAtTheSpeedOfTheirSideOfTheBase)
{
    DiffDrive robot(params(), {});
    // straight: both wheels at v / r = 1.0 / 0.05 = 20 rad/s
    robot.step({1.0, 0.0}, kDt, nullptr);
    EXPECT_DOUBLE_EQ(robot.leftWheelVelocity(), 20.0);
    EXPECT_DOUBLE_EQ(robot.rightWheelVelocity(), 20.0);
    EXPECT_NEAR(robot.leftWheelPosition(), 0.2, 1e-12);
    // turning left in place: the right wheel forward, the left one back, by w * sep / 2 / r
    DiffDrive spin(params(), {});
    spin.step({0.0, 1.0}, kDt, nullptr);
    EXPECT_DOUBLE_EQ(spin.rightWheelVelocity(), 1.0 * 0.15 / 0.05);
    EXPECT_DOUBLE_EQ(spin.leftWheelVelocity(), -1.0 * 0.15 / 0.05);
    EXPECT_NEAR(spin.rightWheelPosition(), 0.03, 1e-12);
    EXPECT_NEAR(spin.leftWheelPosition(), -0.03, 1e-12);
}

TEST(DiffDrive, TheOdometryStartsAtTheOriginAndFollowsTheWheels)
{
    DiffDrive robot(params(), {4.0, -3.0, 1.0});
    EXPECT_DOUBLE_EQ(robot.odometry().x, 0.0);
    EXPECT_DOUBLE_EQ(robot.odometry().yaw, 0.0);
    run(robot, {0.5, 0.0}, 2.0);
    EXPECT_NEAR(robot.odometry().x, 1.0, 1e-9);   // in the odom frame, the robot went along its x
    EXPECT_NEAR(robot.odometry().y, 0.0, 1e-9);
    // a half turn at the end brings the odometry's yaw to about pi
    run(robot, {0.0, 1.0}, kPi);
    EXPECT_NEAR(std::abs(robot.odometry().yaw), kPi, 0.02);
}

TEST(DiffDrive, TheOdometryOfACircleAgreesWithTheTruthInTheShapeOfItsPath)
{
    DiffDrive robot(params(), {2.0, 1.0, 0.7});
    run(robot, {0.4, 0.8}, 6.0);
    // truth and odometry are one motion in two frames: the distance from the start is equal
    EXPECT_NEAR(
        std::hypot(robot.odometry().x, robot.odometry().y),
        std::hypot(robot.pose().x - 2.0, robot.pose().y - 1.0), 1e-4);
    EXPECT_NEAR(robot.odometry().yaw, std::atan2(std::sin(robot.pose().yaw - 0.7), std::cos(robot.pose().yaw - 0.7)), 1e-9);
}

TEST(DiffDrive, AnOdometryThatDriftsIsTheTruthTimesItsScales)
{
    DiffDriveParams p = params();
    p.odom_linear_scale = 1.1;
    p.odom_angular_scale = 0.9;
    DiffDrive robot(p, {});
    run(robot, {0.5, 0.0}, 2.0);
    EXPECT_NEAR(robot.odometry().x, 1.1 * robot.pose().x, 1e-9);
    DiffDrive turner(p, {});
    run(turner, {0.0, 1.0}, 1.0);
    EXPECT_NEAR(turner.odometry().yaw, 0.9 * turner.pose().yaw, 1e-9);
}

TEST(DiffDrive, AWallStopsTheBaseWhereItIs)
{
    const nav2d_sim::GridMap map(nav2d_sim_test::room(), 65);
    DiffDrive robot(params(), {9.0, 0.0, 0.0});
    run(robot, {1.0, 0.0}, 1.0, &map);   // the wall's face is at 9.9: the disk of 0.2 stops at 9.7
    EXPECT_TRUE(robot.collided());
    EXPECT_LE(robot.pose().x, 9.7 + 1e-9);
    EXPECT_GE(robot.pose().x, 9.7 - 0.011);    // within one step of the wall
    EXPECT_DOUBLE_EQ(robot.linearVelocity(), 0.0);
    // the wheels stand still, and so does the odometry
    const Pose2D odometry = robot.odometry();
    robot.step({1.0, 0.0}, kDt, &map);
    EXPECT_DOUBLE_EQ(robot.odometry().x, odometry.x);
    EXPECT_DOUBLE_EQ(robot.leftWheelVelocity(), 0.0);
    // backing away is free
    run(robot, {-1.0, 0.0}, 0.5, &map);
    EXPECT_FALSE(robot.collided());
    EXPECT_LT(robot.pose().x, 9.5);
}

TEST(DiffDrive, WithoutAMapNothingIsAnObstacle)
{
    DiffDrive robot(params(), {});
    run(robot, {1.0, 0.0}, 30.0);
    EXPECT_NEAR(robot.pose().x, 30.0, 1e-6);
    EXPECT_FALSE(robot.collided());
}

TEST(DiffDrive, ParametersOutOfRangeAreRefused)
{
    DiffDriveParams p = params();
    p.wheel_radius = 0.0;
    EXPECT_THROW(DiffDrive(p, {}), std::invalid_argument);
    p = params();
    p.max_linear_acceleration = -1.0;
    EXPECT_THROW(DiffDrive(p, {}), std::invalid_argument);
    p = params();
    p.odom_linear_scale = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(DiffDrive(p, {}), std::invalid_argument);
    EXPECT_THROW(DiffDrive(params(), {std::numeric_limits<double>::infinity(), 0.0, 0.0}), std::invalid_argument);
    DiffDrive robot(params(), {});
    EXPECT_THROW(robot.step({}, 0.0, nullptr), std::invalid_argument);
}
