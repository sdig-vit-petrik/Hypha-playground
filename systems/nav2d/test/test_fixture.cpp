// The recorded mission itself: what the fixture holds. A new recording that is worse (a goal not reached, a lock
// that engaged, a command out of range) is not a fixture to replay.

#include "replay_support.h"

#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Bool.h>

#include "move_base_msgs/MoveBaseStatus.h"

namespace {

using hypha::testing::McapReplay;
using move_base_msgs::MoveBaseStatus;

TEST(Nav2dFixture, TheMissionReachedBothGoalsInTheRoom)
{
    McapReplay file(nav2d_test::kFixture, hypha::Hz(10.0));

    // the mission node's verdict
    const auto done = file.read<std_msgs::Bool>("/nav2d_mission/done");
    const auto failed = file.read<std_msgs::Bool>("/nav2d_mission/failed");
    ASSERT_FALSE(done.empty());
    EXPECT_TRUE(done.back().message.data);
    for (const auto& item : failed) {
        EXPECT_FALSE(item.message.data);
    }

    // move_base's: two goals, both SUCCEEDED, none aborted
    size_t succeeded = 0, aborted = 0;
    for (const auto& item : file.read<MoveBaseStatus>("/move_base/status")) {
        succeeded += item.message.state == MoveBaseStatus::SUCCEEDED ? 1 : 0;
        aborted += item.message.state == MoveBaseStatus::ABORTED ? 1 : 0;
    }
    EXPECT_EQ(succeeded, 2U);
    EXPECT_EQ(aborted, 0U);

    // the plant's truth: the robot ends at the second goal, and drove the room (never off the map)
    const auto truth = file.read<nav_msgs::Odometry>("/ground_truth");
    ASSERT_GT(truth.size(), 1000U);
    EXPECT_NEAR(truth.back().message.pose.pose.position.x, 1.5, 0.35);
    EXPECT_NEAR(truth.back().message.pose.pose.position.y, 6.5, 0.35);
    double reached_x = 0.0;
    for (const auto& item : truth) {
        const double x = item.message.pose.pose.position.x, y = item.message.pose.pose.position.y;
        EXPECT_GT(x, 0.1);
        EXPECT_LT(x, 9.9);
        EXPECT_GT(y, 0.1);
        EXPECT_LT(y, 7.9);
        reached_x = std::max(reached_x, x);
    }
    EXPECT_GT(reached_x, 8.0) << "the first goal is at x = 8.5";
}

TEST(Nav2dFixture, TheCommandsStayInsideTheLimitsOfTheRobotAndTheLockIsOffAfterTheStart)
{
    McapReplay file(nav2d_test::kFixture, hypha::Hz(10.0));
    for (const auto& item : file.read<geometry_msgs::Twist>("/cmd_vel")) {
        EXPECT_LE(std::fabs(item.message.linear.x), 0.22 + 1e-6);
        EXPECT_LE(std::fabs(item.message.angular.z), 2.84 + 1e-6);  // max_angular_velocity of the plant
    }
    size_t locked_late = 0;
    for (const auto& item : file.read<std_msgs::Bool>("/safety_lock")) {
        locked_late += (item.message.data && item.logTime.nanos() * 1e-9 > 5.0) ? 1 : 0;
    }
    EXPECT_EQ(locked_late, 0U);
}

}  // namespace
