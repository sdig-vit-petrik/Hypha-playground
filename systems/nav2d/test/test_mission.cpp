// The mission node on its own, in a StepHarness: when it sends a goal, that it sends it again until move_base says
// the goal is active, that it goes on to the next goal on SUCCEEDED, and when it says done or failed.

#include <unistd.h>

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
        session = std::make_unique<hypha::Node>("nav2d_mission", nav2d_test::config("nav2d_mission.toml"));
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

    std::unique_ptr<hypha::Node>                 session;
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

TEST(MissionLoop, ItStartsTheGoalsAgainWhenTheLastIsReachedAndNeverSaysDone)
{
    const std::string path = (std::filesystem::temp_directory_path() / ("nav2d_mission_loop_" + std::to_string(::getpid()) + ".toml")).string();
    std::ofstream(path) << "include = [\"" << nav2d_test::config("nav2d_mission.toml") << "\"]\nloop = true\n";
    hypha::Node session("nav2d_mission", path);
    Mission node;
    hypha::testing::StepHarness harness(node);
    auto step = [&](double seconds, std::optional<MoveBaseStatus> status = std::nullopt) {
        if (status) {
            harness.deliver(node.status, {*status}, hypha::Time::fromNanos(static_cast<int64_t>(seconds * 1e9)));
        }
        harness.step(node, at(seconds));
        return harness.sent(node.goal);
    };
    step(0.0);
    step(8.0);
    step(8.5, statusOf(MoveBaseStatus::ACTIVE, 8.5, 3.5));
    step(40.0, statusOf(MoveBaseStatus::SUCCEEDED, 8.5, 3.5));
    step(41.0, statusOf(MoveBaseStatus::ACTIVE, 1.5, 6.5));
    step(80.0, statusOf(MoveBaseStatus::SUCCEEDED, 1.5, 6.5));
    EXPECT_EQ(node.laps(), 1U);
    EXPECT_FALSE(node.isDone());
    EXPECT_EQ(node.goalsReached(), 0U);
    // a lap starts with the delay again, and the first goal
    EXPECT_TRUE(step(85.0).empty());
    const auto again = step(88.0);
    ASSERT_EQ(again.size(), 1U);
    EXPECT_DOUBLE_EQ(again[0].pose.position.x, 8.5);
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

TEST(MissionConfig, ItRefusesGoalListsOfDifferentLengths)
{
    // the file with one goal_yaw where it has two goals
    const std::string path = (std::filesystem::temp_directory_path() / ("nav2d_mission_test_" + std::to_string(::getpid()) + ".toml")).string();
    std::ofstream(path) << "include = [\"" << nav2d_test::config("nav2d_mission.toml") << "\"]\ngoal_yaw = [0.0]\n";
    hypha::Node session("nav2d_mission", path);
    EXPECT_THROW(Mission{}, hypha::ConfigError);
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

}  // namespace
