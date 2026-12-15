// amcl over the recorded mission: its scans and the map, and the /tf of the mission (the EKF's odom -> base_link
// and, as it was, amcl's own map -> odom), replayed into the node at the 10 Hz of the laser; the poses it
// publishes are compared with the /amcl_pose that the mission recorded. The filter is seeded (random_seed of
// config/amcl.toml), so the same inputs give the same particles.

#include "amcl/amcl_node.h"
#include "replay_support.h"

namespace {

using amcl::AmclNode;
using hypha::testing::McapReplay;
using hypha::testing::StepHarness;

struct Outcome
{
    std::vector<std::pair<hypha::Time, geometry_msgs::PoseWithCovarianceStamped>> poses;
    size_t                                                                        steps{0};
};

Outcome replayOnce()
{
    hypha::testing::Bus session("amcl", nav2d_test::config("amcl.toml"));
    AmclNode    node;
    StepHarness harness(node);
    McapReplay  replay(nav2d_test::kFixture, hypha::Hz(10.0));
    replay.feed(node.scan);
    replay.feed(node.map_topic);
    nav2d_test::RecordedTransforms transforms;
    transforms.deliverStatic(harness, node.transforms);

    Outcome outcome;
    while (replay.stepDue()) {
        const hypha::CycleTime time = replay.next(harness);
        transforms.deliverBefore(harness, node.transforms, time.now);
        harness.step(node, time);
        ++outcome.steps;
        for (const auto& pose : harness.sent(node.amcl_pose)) {
            outcome.poses.emplace_back(time.now, pose);
        }
    }
    return outcome;
}

TEST(Nav2dReplay, AmclPublishesThePosesTheMissionRecorded)
{
    const Outcome outcome = replayOnce();
    McapReplay golden(nav2d_test::kFixture, hypha::Hz(10.0));
    const auto recorded = golden.read<geometry_msgs::PoseWithCovarianceStamped>("/amcl_pose");
    ASSERT_FALSE(recorded.empty());
    ASSERT_GT(outcome.steps, 1000U);

    // A triggered cycle steps when its scan arrives, a replay at the next deadline: the poses are compared in order,
    // not by the time of their step.
    ASSERT_EQ(outcome.poses.size(), recorded.size());
    size_t far = 0;
    double worst = 0.0;
    for (size_t i = 0; i < recorded.size(); ++i) {
        const geometry_msgs::PoseWithCovarianceStamped& pose = outcome.poses[i].second;
        const geometry_msgs::PoseWithCovarianceStamped& golden_pose = recorded[i].message;
        const double d = std::hypot(golden_pose.pose.pose.position.x - pose.pose.pose.position.x,
                                    golden_pose.pose.pose.position.y - pose.pose.pose.position.y);
        worst = std::max(worst, d);
        far += d > 0.05 ? 1 : 0;
    }
    // the pose of a particle filter, to 5 cm: on the machine that recorded the fixture the poses are the same to the
    // bit; another platform's libm can move a filter, so the test asks for the centimetres
    EXPECT_LE(far * 10, recorded.size()) << far << " of " << recorded.size() << " poses are over 5 cm from the recorded; worst " << worst << " m";
    EXPECT_LT(worst, 0.5);
    // and where the mission ended: at the second goal, (1.5, 6.5)
    EXPECT_NEAR(outcome.poses.back().second.pose.pose.position.x, 1.5, 0.3);
    EXPECT_NEAR(outcome.poses.back().second.pose.pose.position.y, 6.5, 0.3);
}

TEST(Nav2dReplay, AmclReplaysTheSameWayTwice)
{
    const Outcome first = replayOnce();
    const Outcome second = replayOnce();
    ASSERT_EQ(first.poses.size(), second.poses.size());
    for (size_t i = 0; i < first.poses.size(); ++i) {
        ASSERT_EQ(first.poses[i].first, second.poses[i].first);
        ASSERT_EQ(first.poses[i].second.pose.pose.position.x, second.poses[i].second.pose.pose.position.x) << "pose " << i;
        ASSERT_EQ(first.poses[i].second.pose.pose.position.y, second.poses[i].second.pose.pose.position.y) << "pose " << i;
    }
}

}  // namespace
