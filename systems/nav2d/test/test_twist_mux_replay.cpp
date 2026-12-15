// twist_mux over the recorded mission: its inputs, /nav_vel from move_base and /safety_lock from the
// watchdog, replayed into the node, and what it forwards compared with the /cmd_vel that the plant got.

#include "replay_support.h"
#include "twist_mux/twist_mux.h"

namespace {

using hypha::testing::McapReplay;
using hypha::testing::StepHarness;
using twist_mux::TwistMux;

// the names of ports/twist_mux/src/twist_mux_node.cpp
const std::vector<std::string> kVelocities{"navigation", "joystick", "keyboard", "tablet"};
const std::vector<std::string> kLocks{"pause", "loop_closure", "joystick_lock"};

struct Forwarded
{
    std::vector<geometry_msgs::Twist> forwarded;
    std::vector<hypha::Time>          at;
};

Forwarded replayOnce()
{
    // a Node holds the parameter file: feed() reads the topic of a port from it
    hypha::testing::Bus          session("twist_mux", nav2d_test::config("twist_mux.toml"));
    TwistMux             node(kVelocities, kLocks);
    StepHarness          harness(node);
    McapReplay           replay(nav2d_test::kFixture, hypha::Hz(20.0));
    replay.feed(node.velocity("navigation").port);
    replay.feed(node.lock("safety").port);

    Forwarded run;
    while (replay.stepDue()) {
        const hypha::CycleTime time = replay.next(harness);
        harness.step(node, time);
        for (const geometry_msgs::Twist& message : harness.sent(node.cmd_vel_out)) {
            run.forwarded.push_back(message);
            run.at.push_back(time.now);
        }
    }
    return run;
}

TEST(Nav2dReplay, TwistMuxForwardsWhatTheMissionForwarded)
{
    const Forwarded run = replayOnce();
    McapReplay golden(nav2d_test::kFixture, hypha::Hz(20.0));
    const auto recorded = golden.read<geometry_msgs::Twist>("/cmd_vel");
    ASSERT_FALSE(recorded.empty());
    ASSERT_FALSE(run.forwarded.empty());

    EXPECT_EQ(run.forwarded.size(), recorded.size());
    const size_t n = std::min(run.forwarded.size(), recorded.size());
    size_t different = 0;
    for (size_t i = 0; i < n; ++i) {
        const geometry_msgs::Twist& a = run.forwarded[i];
        const geometry_msgs::Twist& b = recorded[i].message;
        if (a.linear.x != b.linear.x || a.linear.y != b.linear.y || a.angular.z != b.angular.z) {
            ++different;
        }
    }
    EXPECT_EQ(different, 0U) << "of " << n << " forwarded commands";
}

TEST(Nav2dReplay, TwistMuxReplaysTheSameWayTwice)
{
    const Forwarded first = replayOnce();
    const Forwarded second = replayOnce();
    ASSERT_EQ(first.forwarded.size(), second.forwarded.size());
    for (size_t i = 0; i < first.forwarded.size(); ++i) {
        EXPECT_EQ(first.forwarded[i].linear.x, second.forwarded[i].linear.x);
        EXPECT_EQ(first.forwarded[i].angular.z, second.forwarded[i].angular.z);
        EXPECT_EQ(first.at[i], second.at[i]);
    }
}

}  // namespace
