// The mission node on its own, in a StepHarness: when it sends a goal, that it sends it again until move_base says
// the goal is active, that it goes on to the next goal on SUCCEEDED, and when it says done or failed.

#include <unistd.h>

#include <algorithm>
#include <filesystem>
#include <fstream>

#include "nav2d/mission.h"
#include "replay_support.h"

namespace {

using move_base_msgs::MoveBaseStatus;
using nav2d::Mission;

constexpr int64_t kSecond = 1'000'000'000;

hypha::CycleTime at(double seconds)
{
    hypha::CycleTime time;
    time.now = hypha::Time::fromNanos(static_cast<int64_t>(seconds * 1e9));
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

MoveBaseStatus statusOf(uint8_t state, double x, double y, const std::string& text = "")
{
    MoveBaseStatus status;
    status.state = state;
    status.goal.pose.position.x = x;
    status.goal.pose.position.y = y;
    status.text = text;
    return status;
}

class MissionStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        session = std::make_unique<hypha::testing::Bus>("nav2d_mission", nav2d_test::config("nav2d_mission.toml"));
        node = std::make_unique<Mission>();
        harness = std::make_unique<hypha::testing::StepHarness>(*node);
    }

    void TearDown() override
    {
        harness.reset();
        node.reset();
        session.reset();
    }

    /// Steps at @p seconds, with @p status delivered when there is one; the goals sent in the step.
    std::vector<geometry_msgs::PoseStamped> step(double seconds, std::optional<MoveBaseStatus> status = std::nullopt)
    {
        if (status) {
            harness->deliver(node->status, {*status}, hypha::Time::fromNanos(static_cast<int64_t>(seconds * 1e9)));
        }
        harness->step(*node, at(seconds));
        return harness->sent(node->goal);
    }

    std::unique_ptr<hypha::testing::Bus>                 session;
    std::unique_ptr<Mission>                     node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

TEST_F(MissionStep, ItSendsTheFirstGoalAfterTheStartDelayAndAgainUntilItIsActive)
{
    EXPECT_TRUE(step(0.0).empty());
    EXPECT_TRUE(step(7.9).empty());
    const auto first = step(8.0);   // start_delay_s of the file
    ASSERT_EQ(first.size(), 1U);
    EXPECT_EQ(first[0].header.frame_id, "map");
    EXPECT_DOUBLE_EQ(first[0].pose.position.x, 8.5);
    EXPECT_DOUBLE_EQ(first[0].pose.position.y, 3.5);
    EXPECT_TRUE(step(10.9).empty());                 // resend_s: 3 s
    EXPECT_EQ(step(11.0).size(), 1U);                // a goal sent before move_base is up is lost: again
    // move_base has it: no more
    EXPECT_TRUE(step(11.5, statusOf(MoveBaseStatus::ACTIVE, 8.5, 3.5)).empty());
    EXPECT_TRUE(step(30.0).empty());
}

TEST_F(MissionStep, ItGoesOnToTheNextGoalWhenOneIsReachedAndIsDoneWhenAllAre)
{
    step(0.0);
    step(8.0);
    step(8.5, statusOf(MoveBaseStatus::ACTIVE, 8.5, 3.5));
    // a SUCCEEDED of another goal is not this one's
    EXPECT_TRUE(step(20.0, statusOf(MoveBaseStatus::SUCCEEDED, 1.0, 1.0)).empty());
    EXPECT_EQ(node->goalsReached(), 0U);
    // this one's: the second goal goes out in the next step that is due
    const auto second = step(60.0, statusOf(MoveBaseStatus::SUCCEEDED, 8.5, 3.5));
    EXPECT_EQ(node->goalsReached(), 1U);
    ASSERT_EQ(second.size(), 1U);
    EXPECT_DOUBLE_EQ(second[0].pose.position.x, 1.5);
    EXPECT_DOUBLE_EQ(second[0].pose.position.y, 6.5);
    EXPECT_FALSE(node->isDone());
    step(61.0, statusOf(MoveBaseStatus::ACTIVE, 1.5, 6.5));
    step(100.0, statusOf(MoveBaseStatus::SUCCEEDED, 1.5, 6.5));
    EXPECT_TRUE(node->isDone());
    EXPECT_FALSE(node->hasFailed());
    ASSERT_EQ(harness->sent(node->done).size(), 1U);
    EXPECT_TRUE(harness->sent(node->done)[0].data);
    // and it sends no more
    EXPECT_TRUE(step(110.0).empty());
}

TEST_F(MissionStep, AnAbortedGoalFailsTheMission)
{
    step(0.0);
    step(8.0);
    step(8.5, statusOf(MoveBaseStatus::ACTIVE, 8.5, 3.5));
    step(40.0, statusOf(MoveBaseStatus::ABORTED, 8.5, 3.5, "Failed to find a valid plan."));
    EXPECT_TRUE(node->hasFailed());
    EXPECT_FALSE(node->isDone());
    ASSERT_EQ(harness->sent(node->failed).size(), 1U);
    EXPECT_TRUE(harness->sent(node->failed)[0].data);
    EXPECT_TRUE(step(50.0).empty());
}

TEST_F(MissionStep, AMissionThatTakesLongerThanItsTimeoutFails)
{
    step(0.0);
    step(8.0);
    step(8.5, statusOf(MoveBaseStatus::ACTIVE, 8.5, 3.5));
    step(239.0);
    EXPECT_FALSE(node->hasFailed());
    step(241.0);   // timeout_s of the file: 240
    EXPECT_TRUE(node->hasFailed());
}

/// A mission of the file's two goals, given extra keys; the harness steps it.
struct LoopRig
{
    explicit LoopRig(const std::string& extra, const std::string& tag)
    {
        path = (std::filesystem::temp_directory_path() / ("nav2d_mission_" + tag + "_" + std::to_string(::getpid()) + ".toml")).string();
        std::ofstream(path) << "include = [\"" << nav2d_test::config("nav2d_mission.toml") << "\"]\n" << extra;
        session = std::make_unique<hypha::testing::Bus>("nav2d_mission", path);
        node = std::make_unique<Mission>();
        harness = std::make_unique<hypha::testing::StepHarness>(*node);
    }
    ~LoopRig()
    {
        harness.reset();
        node.reset();
        session.reset();
        std::error_code ignored;
        std::filesystem::remove(path, ignored);
    }
    std::vector<geometry_msgs::PoseStamped> step(double seconds, std::optional<MoveBaseStatus> status = std::nullopt)
    {
        if (status) {
            harness->deliver(node->status, {*status}, hypha::Time::fromNanos(static_cast<int64_t>(seconds * 1e9)));
        }
        harness->step(*node, at(seconds));
        return harness->sent(node->goal);
    }
    /// One goal driven to its end: sent, ACTIVE, and @p end ; returns the goal that was sent.
    geometry_msgs::PoseStamped drive(double& t, uint8_t end)
    {
        std::vector<geometry_msgs::PoseStamped> sent;
        for (int i = 0; i < 100 && sent.empty(); ++i) {
            t += 1.0;
            sent = step(t);
        }
        EXPECT_FALSE(sent.empty());
        const geometry_msgs::PoseStamped goal = sent.front();
        step(t + 0.5, statusOf(MoveBaseStatus::ACTIVE, goal.pose.position.x, goal.pose.position.y));
        t += 20.0;
        step(t, statusOf(end, goal.pose.position.x, goal.pose.position.y, "test"));
        return goal;
    }
    std::string                                  path;
    std::unique_ptr<hypha::testing::Bus>                 session;
    std::unique_ptr<Mission>                     node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

TEST(MissionLoop, ItStartsTheGoalsAgainAtOnceWhenTheLastIsReachedAndNeverSaysDone)
{
    LoopRig rig("loop = true\n", "loop");
    double t = 0.0;
    rig.step(t);
    t = 8.0;
    // lap one: the file's two goals in the file's order (no shuffle)
    EXPECT_DOUBLE_EQ(rig.drive(t, MoveBaseStatus::SUCCEEDED).pose.position.x, 8.5);
    EXPECT_DOUBLE_EQ(rig.drive(t, MoveBaseStatus::SUCCEEDED).pose.position.x, 1.5);
    EXPECT_EQ(rig.node->laps(), 1U);
    EXPECT_FALSE(rig.node->isDone());
    EXPECT_FALSE(rig.node->hasFailed());
    // and the next lap starts in the next step, with no delay of the start
    const auto again = rig.step(t + 0.1);
    ASSERT_EQ(again.size(), 1U);
    EXPECT_DOUBLE_EQ(again[0].pose.position.x, 8.5);
}

TEST(MissionLoop, ItSkipsAGoalThatIsAbortedOrNotReachedAndGoesOn)
{
    LoopRig rig("loop = true\ngoal_timeout_s = 30.0\n", "skip");
    double t = 0.0;
    rig.step(t);
    t = 8.0;
    // an aborted goal: the next goal is sent in that very step, and nothing has failed
    EXPECT_DOUBLE_EQ(rig.drive(t, MoveBaseStatus::ABORTED).pose.position.x, 8.5);
    EXPECT_EQ(rig.node->skipped(), 1U);
    EXPECT_FALSE(rig.node->hasFailed());
    const auto next = rig.harness->sent(rig.node->goal);
    ASSERT_EQ(next.size(), 1U);
    EXPECT_DOUBLE_EQ(next[0].pose.position.x, 1.5);
    // that goal never gets there: given up on goal_timeout_s after it was sent
    rig.step(t + 1.0, statusOf(MoveBaseStatus::ACTIVE, 1.5, 6.5));
    rig.step(t + 29.0);
    EXPECT_EQ(rig.node->skipped(), 1U);
    rig.step(t + 31.0);
    EXPECT_EQ(rig.node->skipped(), 2U);
    EXPECT_FALSE(rig.node->hasFailed());
}

TEST(MissionLoop, WithShuffleEachLapVisitsEveryGoalOnceInAnOrderOfItsOwn)
{
    // four goals; two laps of each order are drawn from the seed, and each lap is a permutation
    LoopRig rig("loop = true\nshuffle = true\nseed = 3\ngoal_x = [1.0, 2.0, 3.0, 4.0]\ngoal_y = [1.0, 1.0, 1.0, 1.0]\ngoal_yaw = [0.0, 0.0, 0.0, 0.0]\n", "shuffle");
    double t = 0.0;
    rig.step(t);
    t = 8.0;
    std::vector<std::vector<int>> laps;
    int previous_last = -1;
    for (int lap = 0; lap < 6; ++lap) {
        std::vector<int> order;
        for (int g = 0; g < 4; ++g) {
            order.push_back(static_cast<int>(rig.drive(t, MoveBaseStatus::SUCCEEDED).pose.position.x));
        }
        rig.step(t + 0.1);
        t += 0.1;
        std::vector<int> sorted = order;
        std::sort(sorted.begin(), sorted.end());
        EXPECT_EQ(sorted, (std::vector<int>{1, 2, 3, 4})) << "lap " << lap;
        EXPECT_NE(order.front(), previous_last) << "lap " << lap << " starts where the last ended";
        previous_last = order.back();
        laps.push_back(order);
    }
    bool differ = false;
    for (size_t i = 1; i < laps.size(); ++i) {
        differ = differ || laps[i] != laps[0];
    }
    EXPECT_TRUE(differ) << "six laps in the same order";
    EXPECT_EQ(rig.node->laps(), 6U);
}

TEST(MissionConfig, ItRefusesGoalListsOfDifferentLengths)
{
    // the file with one goal_yaw where it has two goals
    const std::string path = (std::filesystem::temp_directory_path() / ("nav2d_mission_test_" + std::to_string(::getpid()) + ".toml")).string();
    std::ofstream(path) << "include = [\"" << nav2d_test::config("nav2d_mission.toml") << "\"]\ngoal_yaw = [0.0]\n";
    hypha::testing::Bus session("nav2d_mission", path);
    EXPECT_THROW(Mission{}, hypha::ConfigError);
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

}  // namespace
