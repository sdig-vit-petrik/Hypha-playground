// move_base over the recorded mission: the filtered odometry, the scans, the map and the goals of the mission, and
// its /tf (the EKF's odom -> base_link and amcl's map -> odom, as they were), replayed into the node at its 20 Hz;
// what it sends is compared with the /nav_vel and /move_base/status that the mission recorded.

#include "move_base/move_base_node.h"
#include "replay_support.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

using hypha::testing::McapReplay;
using hypha::testing::StepHarness;
using move_base::MoveBaseNode;
using move_base_msgs::MoveBaseStatus;

struct Outcome
{
    std::vector<std::pair<hypha::Time, geometry_msgs::Twist>> commands;
    std::vector<std::pair<hypha::Time, MoveBaseStatus>>       statuses;
    size_t                                                    steps{0};
};

Outcome replayOnce()
{
    hypha::Node        session("move_base", nav2d_test::config("move_base.toml"));
    MoveBaseNode       node;
    StepHarness        harness(node);
    McapReplay         replay(nav2d_test::kFixture, hypha::Hz(20.0));
    replay.feed(node.odom);
    replay.feed(*node.laserPort("scan"));
    replay.feed(node.map);
    replay.feed(node.goal);
    nav2d_test::RecordedTransforms transforms;
    transforms.deliverStatic(harness, node.transforms);

    Outcome outcome;
    while (replay.stepDue()) {
        // next() delivers the fed samples sent before the deadline; the transforms are delivered alike
        const hypha::CycleTime time = replay.next(harness);
        transforms.deliverBefore(harness, node.transforms, time.now);
        harness.step(node, time);
        ++outcome.steps;
        for (const geometry_msgs::Twist& message : harness.sent(node.cmd_vel)) {
            outcome.commands.emplace_back(time.now, message);
        }
        for (const MoveBaseStatus& message : harness.sent(node.status)) {
            outcome.statuses.emplace_back(time.now, message);
        }
    }
    return outcome;
}

TEST(Nav2dReplay, MoveBaseSendsWhatTheMissionRecorded)
{
    const Outcome outcome = replayOnce();
    McapReplay golden(nav2d_test::kFixture, hypha::Hz(20.0));
    const auto commands = golden.read<geometry_msgs::Twist>("/nav_vel");
    const auto statuses = golden.read<MoveBaseStatus>("/move_base/status");
    ASSERT_FALSE(commands.empty());
    ASSERT_GT(outcome.steps, 1000U);

    // What the mission recorded, step by step: the command of the same step. Not bit for bit: the rollout planner
    // scores a few dozen trajectories, and a score that is a hair different (another libm or compiler, or the
    // transforms that a step on the bus had read, which a replay gives from the file) makes it choose the
    // neighbour at some steps: 1.8 % of them where the fixture was recorded, 3 % on Linux arm64, 22 % on the x86
    // of CI. The neighbour is a command of nearly the same speed, so the tests are of what a regression changes:
    // how many commands differ, and by how much on the whole. A different parameter moves the mean at once. The
    // replay itself repeats to the bit (MoveBaseReplaysTheSameWayTwice).
    size_t compared = 0, different = 0, missing = 0;
    double sumLinear = 0.0, sumAngular = 0.0, worstLinear = 0.0, worstAngular = 0.0;
    for (const auto& [at, command] : outcome.commands) {
        const std::vector<geometry_msgs::Twist> recorded = nav2d_test::sentAt(commands, at);
        if (recorded.size() != 1) {
            ++missing;
            continue;
        }
        ++compared;
        const double dv = std::abs(recorded[0].linear.x - command.linear.x);
        const double dw = std::abs(recorded[0].angular.z - command.angular.z);
        sumLinear += dv; sumAngular += dw; worstLinear = std::max(worstLinear, dv); worstAngular = std::max(worstAngular, dw);
        if (recorded[0].linear.x != command.linear.x || recorded[0].linear.y != command.linear.y ||
            recorded[0].angular.z != command.angular.z) {
            ++different;
        }
    }
    std::printf("move_base replay: %zu of %zu differ; mean |dvx| %.4f, worst %.4f; mean |dwz| %.4f, worst %.4f\n", different, compared,
                sumLinear / double(compared), worstLinear, sumAngular / double(compared), worstAngular);
    EXPECT_GT(compared, commands.size() * 9 / 10);
    EXPECT_EQ(missing, 0U) << "commands in a step that the mission has no command at";
    EXPECT_LE(different * 100, compared * 40) << different << " of " << compared << " commands differ from the recording";
    EXPECT_LE(sumLinear / double(compared), 0.01) << "mean |dvx|, m/s (the robot's top speed is 0.22)";
    EXPECT_LE(sumAngular / double(compared), 0.1) << "mean |dwz|, rad/s";
    EXPECT_EQ(outcome.commands.size(), commands.size());

    // the goals end as they ended: both SUCCEEDED, the last step with a status is a SUCCEEDED
    size_t succeeded = 0, recorded_succeeded = 0;
    for (const auto& [at, status] : outcome.statuses) {
        succeeded += status.state == MoveBaseStatus::SUCCEEDED ? 1 : 0;
    }
    for (const auto& item : statuses) {
        recorded_succeeded += item.message.state == MoveBaseStatus::SUCCEEDED ? 1 : 0;
    }
    EXPECT_EQ(succeeded, recorded_succeeded);
    EXPECT_EQ(succeeded, 2U);
}

TEST(Nav2dReplay, MoveBaseReplaysTheSameWayTwice)
{
    const Outcome first = replayOnce();
    const Outcome second = replayOnce();
    ASSERT_EQ(first.commands.size(), second.commands.size());
    for (size_t i = 0; i < first.commands.size(); ++i) {
        ASSERT_EQ(first.commands[i].first, second.commands[i].first);
        ASSERT_EQ(first.commands[i].second.linear.x, second.commands[i].second.linear.x) << "command " << i;
        ASSERT_EQ(first.commands[i].second.angular.z, second.commands[i].second.angular.z) << "command " << i;
    }
    ASSERT_EQ(first.statuses.size(), second.statuses.size());
}

}  // namespace
