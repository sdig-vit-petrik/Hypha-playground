// safety_watchdog over the recorded mission: the ~/state of the three nodes it watches, as they published it, at
// its 10 Hz. The mission was healthy, so the lock must be released and stay so; and the same states with one
// node's left out are a node that went silent, which must lock.

#include "replay_support.h"
#include "safety_watchdog/safety_watchdog.h"

namespace {

using hypha::testing::McapReplay;
using hypha::testing::StepHarness;
using safety_watchdog::SafetyWatchdog;

struct Outcome
{
    std::vector<std::pair<hypha::Time, bool>> locks;
    std::vector<std::string>                  lastProblems;
};

/// Replays the states of the nodes named in @p fed (the others say nothing).
Outcome replayOnce(const std::vector<std::string>& fed)
{
    hypha::testing::Bus      session("safety_watchdog", nav2d_test::config("safety_watchdog.toml"));
    SafetyWatchdog   node;
    StepHarness      harness(node);
    McapReplay       replay(nav2d_test::kFixture, hypha::Hz(10.0));
    for (const std::string& name : fed) {
        replay.feed(*node.statePort(name));
    }
    // the states stop with the mission; the watchdog goes on a while, as it did
    replay.endAt(hypha::Time::fromNanos(130'000'000'000));

    Outcome outcome;
    while (replay.stepDue()) {
        const hypha::CycleTime time = replay.next(harness);
        harness.step(node, time);
        for (const std_msgs::Bool& message : harness.sent(node.lock)) {
            outcome.locks.emplace_back(time.now, message.data);
        }
        if (time.now.nanos() * 1e-9 < 60.0) {
            outcome.lastProblems = node.problems();  // in the middle of the mission, while the others still report
        }
    }
    return outcome;
}

const std::vector<std::string> kWatched{"amcl", "move_base", "ekf_localization_node"};

TEST(Nav2dReplay, SafetyWatchdogReleasesTheLockAndKeepsItReleasedOverTheMission)
{
    const Outcome outcome = replayOnce(kWatched);
    ASSERT_GT(outcome.locks.size(), 1000U);

    // locked at the start, until the nodes have been healthy for release_after_s
    EXPECT_TRUE(outcome.locks.front().second);
    size_t released_at = 0;
    while (released_at < outcome.locks.size() && outcome.locks[released_at].second) {
        ++released_at;
    }
    ASSERT_LT(released_at, outcome.locks.size());
    EXPECT_LT(outcome.locks[released_at].first.nanos() * 1e-9, 12.0);

    // and then never locked again, while the states last: as the recorded /safety_lock
    McapReplay golden(nav2d_test::kFixture, hypha::Hz(10.0));
    hypha::Time statesEnd = hypha::Time::fromNanos(0);
    for (const auto& item : golden.read<hypha_msgs::NodeState>("/amcl/state")) {
        statesEnd = std::max(statesEnd, item.logTime);
    }
    size_t locked_after = 0;
    for (size_t i = released_at; i < outcome.locks.size() && outcome.locks[i].first < statesEnd; ++i) {
        locked_after += outcome.locks[i].second ? 1 : 0;
    }
    EXPECT_EQ(locked_after, 0U);

    const auto recorded = golden.read<std_msgs::Bool>("/safety_lock");
    ASSERT_FALSE(recorded.empty());
    size_t recorded_locked = 0;
    for (const auto& item : recorded) {
        recorded_locked += (item.message.data && item.logTime.nanos() * 1e-9 > 12.0) ? 1 : 0;
    }
    EXPECT_EQ(recorded_locked, 0U);
}

TEST(Nav2dReplay, SafetyWatchdogLocksWhenANodeOfTheMissionSaysNothing)
{
    // the states of the EKF are left out: after state_timeout_s of the start, or of its last, it is silent
    const Outcome outcome = replayOnce({"amcl", "move_base"});
    ASSERT_FALSE(outcome.locks.empty());
    // locked well before the end of the states, with the one node named: the others reported all along
    size_t locked_at_60 = 0;
    for (const auto& [at, locked] : outcome.locks) {
        if (at.nanos() * 1e-9 > 25.0 && at.nanos() * 1e-9 < 60.0) {
            locked_at_60 += locked ? 0 : 1;
        }
    }
    EXPECT_EQ(locked_at_60, 0U) << "steps between 25 s and 60 s that were not locked";
    ASSERT_EQ(outcome.lastProblems.size(), 1U);
    EXPECT_EQ(outcome.lastProblems.front().rfind("ekf_localization_node has not reported", 0), 0U) << outcome.lastProblems.front();
}

TEST(Nav2dReplay, SafetyWatchdogReplaysTheSameWayTwice)
{
    const Outcome first = replayOnce(kWatched);
    const Outcome second = replayOnce(kWatched);
    ASSERT_EQ(first.locks.size(), second.locks.size());
    for (size_t i = 0; i < first.locks.size(); ++i) {
        ASSERT_EQ(first.locks[i], second.locks[i]) << "step " << i;
    }
}

}  // namespace
