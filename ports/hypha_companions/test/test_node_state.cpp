// The state of a step from its inputs, and a supervisor's verdict on a NodeState (companions/node_state.h).

#include <hypha/companions/node_state.h>
#include <hypha/testing.h>

#include <gtest/gtest.h>
#include <std_msgs/Float64.h>

#include <string>
#include <vector>

namespace {

using hypha_msgs::NodeCheck;
using hypha_msgs::NodeState;
using hypha_msgs::RequiredInput;

NodeState said(uint8_t state, const std::vector<uint8_t>& verdicts = {}, const std::vector<uint8_t>& checks = {}, bool stagnant = false)
{
    NodeState node;
    node.state = state;
    for (const uint8_t verdict : verdicts) {
        node.inputs.emplace_back().verdict = verdict;
        node.inputs.back().stagnant = stagnant;
    }
    for (const uint8_t level : checks) {
        node.checks.emplace_back().level = level;
    }
    return node;
}

}  // namespace

TEST(NodeStateJudged, AReadyNodeIsJudgedByItsInputsAndChecksToo)
{
    using hypha::companions::judged;
    EXPECT_EQ(judged(said(NodeState::READY)), NodeState::READY);
    EXPECT_EQ(judged(said(NodeState::READY, {RequiredInput::USABLE}, {NodeCheck::OK, NodeCheck::WARN})), NodeState::READY);
    EXPECT_EQ(judged(said(NodeState::READY, {RequiredInput::USABLE, RequiredInput::STALE})), NodeState::DEGRADED);
    EXPECT_EQ(judged(said(NodeState::READY, {RequiredInput::USABLE}, {}, true)), NodeState::DEGRADED);
    EXPECT_EQ(judged(said(NodeState::READY, {}, {NodeCheck::ERROR})), NodeState::DEGRADED);
    EXPECT_EQ(judged(said(NodeState::READY, {}, {NodeCheck::STALE})), NodeState::DEGRADED);
    EXPECT_EQ(judged(said(NodeState::READY, {RequiredInput::NEVER_ARRIVED})), NodeState::WAITING);
    EXPECT_EQ(judged(said(NodeState::READY, {}, {NodeCheck::NOT_SET})), NodeState::WAITING);
}

TEST(NodeStateJudged, TheWordOfTheNodeCountsAndDegradedIsWorseThanWaiting)
{
    using hypha::companions::judged;
    EXPECT_EQ(judged(said(NodeState::WAITING)), NodeState::WAITING);
    EXPECT_EQ(judged(said(NodeState::DEGRADED, {RequiredInput::NEVER_ARRIVED})), NodeState::DEGRADED);
    EXPECT_EQ(judged(said(NodeState::WAITING, {RequiredInput::STALE})), NodeState::DEGRADED);
}

TEST(NodeStateOfInputs, TheFirstInputThatIsNotInOrderSaysWhy)
{
    hypha::Cycle                    cycle("main");
    hypha::Arrivals<std_msgs::Float64> first{cycle, hypha::Topic{"/first"}};
    hypha::Arrivals<std_msgs::Float64> second{cycle, hypha::Topic{"/second"}};
    hypha::testing::StepHarness     harness{cycle};
    int64_t                         nanos = 1'000'000'000;
    const auto                      step = [&] {
        hypha::CycleTime time;
        time.now = hypha::Time::fromNanos(nanos += 1'000'000);
        harness.step([&](const hypha::CycleTime&) { return hypha::companions::stateOf(first, "cloud", second, "IMU"); }, time);
        return harness.state();
    };
    using Level = hypha::State::Level;

    EXPECT_EQ(step().level(), Level::Waiting);
    EXPECT_EQ(step().reason(), "no cloud yet");
    harness.set(first, {std_msgs::Float64{}});
    EXPECT_EQ(step().reason(), "no IMU yet");
    harness.set(first, {std_msgs::Float64{}});
    harness.set(second, {std_msgs::Float64{}});
    EXPECT_EQ(step().level(), Level::Ready);
    harness.setStagnant(second, true);
    EXPECT_EQ(step().level(), Level::Degraded);
    EXPECT_EQ(step().reason(), "the IMU is stagnant");
}
