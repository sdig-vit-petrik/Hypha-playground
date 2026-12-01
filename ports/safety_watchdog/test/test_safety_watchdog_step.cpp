// The node's step without a bus: hypha::testing::StepHarness delivers the `~/state` of the nodes
// and runs SafetyWatchdog::step() at 10 Hz, with a node registry the test writes. The parameter
// file is test/safety_watchdog_test.toml with the keys a test changes.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "parameter_file.h"
#include "safety_watchdog/safety_watchdog.h"

#include <gtest/gtest.h>

#include <memory>
#include <set>
#include <string>
#include <vector>

namespace {

using hypha::Time;
using hypha_msgs::NodeState;
using safety_watchdog::SafetyWatchdog;

constexpr int64_t kStart = 100'000'000'000;  // 100 s
constexpr int64_t kStep = 100'000'000;       // 10 Hz

hypha::CycleTime at(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

NodeState stateOf(const std::string& node, uint8_t state = NodeState::INPUTS_USABLE)
{
    NodeState message;
    message.node = node;
    message.state = state;
    return message;
}

hypha_msgs::RequiredInput inputOf(const std::string& topic, uint8_t verdict, bool stagnant = false, bool ignored = false)
{
    hypha_msgs::RequiredInput input;
    input.topic = topic;
    input.verdict = verdict;
    input.stagnant = stagnant;
    input.ignored = ignored;
    return input;
}

class SafetyWatchdogStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->build("");
    }

    void TearDown() override
    {
        this->clear();
    }

    void clear()
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
        this->parameters.reset();
    }

    void build(const std::string& overrides)
    {
        this->clear();
        this->parameters = std::make_unique<safety_watchdog_test::ParameterFile>(SAFETY_WATCHDOG_TEST_CONFIG, overrides);
        this->configuration = std::make_unique<hypha::ConfigContext>(this->parameters->path());
        this->node = std::make_unique<SafetyWatchdog>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
        this->now = kStart;
        this->alive = {"alpha", "beta"};
        this->node->setRegistry([this] {
            std::vector<hypha::NodeInfo> nodes;
            for (const std::string& name : this->alive) {
                hypha::NodeInfo info;
                info.name = name;
                info.alive = true;
                nodes.push_back(info);
            }
            for (const std::string& name : this->dead) {
                hypha::NodeInfo info;
                info.name = name;
                info.alive = false;
                nodes.push_back(info);
            }
            return nodes;
        });
    }

    /// One step, one period on; the nodes in @p report say their state, as they do once a second.
    void tick(const std::vector<NodeState>& report = {})
    {
        this->now += kStep;
        for (const NodeState& state : report) {
            if (auto* port = this->node->statePort(state.node)) {
                this->harness->deliver(*port, {state}, Time::fromNanos(this->now));
            }
        }
        // the wildcard gives one sample a step (see the header): the states of the other nodes, in turn
        if (auto* wildcard = this->node->wildcardPort()) {
            std::vector<NodeState> others;
            for (const NodeState& state : report) {
                if (this->node->statePort(state.node) == nullptr) {
                    others.push_back(state);
                }
            }
            if (!others.empty()) {
                this->harness->deliver(*wildcard, {others[this->turn++ % others.size()]}, Time::fromNanos(this->now));
            }
        }
        this->harness->step(*this->node, at(this->now));
    }

    /// Steps for @p seconds, with the report of each node repeated every second.
    void run(double seconds, const std::vector<NodeState>& report)
    {
        const int steps = static_cast<int>(seconds / 0.1 + 0.5);
        for (int i = 0; i < steps; ++i) {
            this->tick(i % 10 == 0 ? report : std::vector<NodeState>{});
        }
    }

    bool lockSent() const
    {
        const auto& sent = this->harness->sent(this->node->lock);
        EXPECT_EQ(sent.size(), 1U);
        return !sent.empty() && sent.back().data;
    }

    std::vector<NodeState> healthy() const
    {
        return {stateOf("alpha"), stateOf("beta")};
    }

    std::unique_ptr<safety_watchdog_test::ParameterFile> parameters;
    std::unique_ptr<hypha::ConfigContext>                configuration;
    std::unique_ptr<SafetyWatchdog>                      node;
    std::unique_ptr<hypha::testing::StepHarness>         harness;
    int64_t                                              now{kStart};
    std::set<std::string>                                alive;
    std::set<std::string>                                dead;
    size_t                                               turn{0};
};

TEST_F(SafetyWatchdogStep, ItIsLockedUntilTheNodesHaveBeenHealthyForReleaseAfter)
{
    this->tick(this->healthy());
    EXPECT_TRUE(this->node->locked());  // it has not looked for long: no all-clear yet
    EXPECT_TRUE(this->lockSent());
    this->run(0.8, this->healthy());
    EXPECT_TRUE(this->node->locked());
    this->run(0.4, this->healthy());  // 1 s of health (release_after_s)
    EXPECT_FALSE(this->node->locked());
    EXPECT_FALSE(this->lockSent());
    EXPECT_TRUE(this->node->problems().empty());
}

TEST_F(SafetyWatchdogStep, ADegradedNodeLocksAtOnceAndNamesTheInputsAndTheCheck)
{
    this->run(2.0, this->healthy());
    ASSERT_FALSE(this->node->locked());

    NodeState degraded = stateOf("alpha", NodeState::DEGRADED);
    using hypha_msgs::RequiredInput;
    degraded.inputs = {
        inputOf("/odom", RequiredInput::USABLE),
        inputOf("/scan", RequiredInput::STALE),
        inputOf("/fix", RequiredInput::USABLE, true),
        inputOf("/imu", RequiredInput::STALE, false, true),  // ignored: its fault does not count
    };
    hypha_msgs::NodeCheck check;
    check.name = "laser";
    check.level = diagnostic_msgs::DiagnosticStatus::ERROR;
    check.message = "no scan";
    degraded.checks.push_back(check);
    this->tick({degraded, stateOf("beta")});
    EXPECT_TRUE(this->node->locked());
    EXPECT_TRUE(this->lockSent());
    ASSERT_EQ(this->node->problems().size(), 1U);
    EXPECT_EQ(this->node->problems()[0], "alpha is DEGRADED (input /scan stale, input /fix stagnant, laser: no scan)");

    // the diagnostics say the same: one task, at ERROR
    const auto& diagnostics = this->harness->sent(this->node->diagnostics);
    ASSERT_FALSE(diagnostics.empty());
    ASSERT_FALSE(diagnostics.back().status.empty());
    EXPECT_EQ(diagnostics.back().status[0].level, diagnostic_msgs::DiagnosticStatus::ERROR);
    EXPECT_NE(diagnostics.back().status[0].message.find("alpha is DEGRADED"), std::string::npos);
}

TEST_F(SafetyWatchdogStep, TheLockIsReleasedOnlyAfterTheNodeHasBeenHealthyForReleaseAfter)
{
    this->run(2.0, this->healthy());
    this->tick({stateOf("alpha", NodeState::DEGRADED), stateOf("beta")});
    ASSERT_TRUE(this->node->locked());

    // healthy again: not at once, not after 0.5 s, after 1 s
    this->tick(this->healthy());
    EXPECT_TRUE(this->node->locked());
    this->run(0.5, {});
    EXPECT_TRUE(this->node->locked());
    this->run(0.6, this->healthy());
    EXPECT_FALSE(this->node->locked());

    // a second problem in the middle of the wait starts the wait again
    this->tick({stateOf("beta", NodeState::DEGRADED), stateOf("alpha")});
    ASSERT_TRUE(this->node->locked());
    this->tick(this->healthy());
    this->run(0.7, {});
    this->tick({stateOf("alpha", NodeState::DEGRADED), stateOf("beta")});
    EXPECT_TRUE(this->node->locked());
    this->run(0.8, this->healthy());
    EXPECT_TRUE(this->node->locked());
    this->run(0.4, this->healthy());
    EXPECT_FALSE(this->node->locked());
}

TEST_F(SafetyWatchdogStep, ANodeThatGoesSilentLocksAfterTheStateTimeout)
{
    this->run(2.0, this->healthy());
    ASSERT_FALSE(this->node->locked());
    // beta says nothing more; alpha goes on
    for (int second = 0; second < 2; ++second) {
        this->run(1.0, {stateOf("alpha")});
    }
    EXPECT_FALSE(this->node->locked());  // 2 s of silence: under the 3 s
    this->run(1.2, {stateOf("alpha")});
    EXPECT_TRUE(this->node->locked());
    ASSERT_EQ(this->node->problems().size(), 1U);
    EXPECT_EQ(this->node->problems()[0].rfind("beta has been silent for", 0), 0U);
}

TEST_F(SafetyWatchdogStep, ANodeThatNeverReportsLocksAfterTheStartupGrace)
{
    // alpha reports; beta is not started. Within the 5 s grace it is no problem to the lock's release
    this->run(4.5, {stateOf("alpha")});
    EXPECT_TRUE(this->node->problems().empty());
    EXPECT_FALSE(this->node->locked());
    this->run(1.0, {stateOf("alpha")});
    EXPECT_TRUE(this->node->locked());
    ASSERT_EQ(this->node->problems().size(), 1U);
    EXPECT_EQ(this->node->problems()[0], "beta has not reported in 5.0 s");

    // and it starts: the lock is released after release_after_s
    this->run(1.2, this->healthy());
    EXPECT_FALSE(this->node->locked());
}

TEST_F(SafetyWatchdogStep, ANodeThatIsNotAliveInTheRegistryLocksWithoutWaitingForTheTimeout)
{
    this->run(2.0, this->healthy());
    ASSERT_FALSE(this->node->locked());
    this->alive = {"beta"};
    this->dead = {"alpha"};
    // the registry is read once a second; the states of alpha are still fresh
    for (int i = 0; i < 12 && !this->node->locked(); ++i) {
        this->tick(this->healthy());
    }
    EXPECT_TRUE(this->node->locked());
    ASSERT_EQ(this->node->problems().size(), 1U);
    EXPECT_EQ(this->node->problems()[0], "alpha is not alive in the node registry");
}

TEST_F(SafetyWatchdogStep, AFailingRegistryLeavesTheJudgmentToTheStates)
{
    this->node->setRegistry([]() -> std::vector<hypha::NodeInfo> { throw std::runtime_error("no node"); });
    this->run(2.0, this->healthy());
    EXPECT_FALSE(this->node->locked());
    this->tick({stateOf("alpha", NodeState::DEGRADED), stateOf("beta")});
    EXPECT_TRUE(this->node->locked());
}

TEST_F(SafetyWatchdogStep, AWaitingNodeLocksOnlyWithLockOnWaiting)
{
    this->run(2.0, this->healthy());
    this->tick({stateOf("alpha", NodeState::WAITING), stateOf("beta")});
    EXPECT_FALSE(this->node->locked());

    this->build("lock_on_waiting = true\n");
    this->run(2.0, this->healthy());
    ASSERT_FALSE(this->node->locked());
    this->tick({stateOf("alpha", NodeState::WAITING), stateOf("beta")});
    EXPECT_TRUE(this->node->locked());
    EXPECT_EQ(this->node->problems().at(0), "alpha is WAITING");

    // the inputs that never arrived are named
    NodeState waiting = stateOf("alpha", NodeState::WAITING);
    waiting.inputs = {inputOf("/map", hypha_msgs::RequiredInput::NEVER_ARRIVED),
                      inputOf("/odom", hypha_msgs::RequiredInput::USABLE)};
    this->tick({waiting, stateOf("beta")});
    EXPECT_EQ(this->node->problems().at(0), "alpha is WAITING (input /map never arrived)");
}

TEST_F(SafetyWatchdogStep, WithWatchAllEveryNodeOfTheBusCountsExceptTheIgnoredOnes)
{
    // 5 nodes besides alpha and beta's own ports: the wildcard gives one state a step, in turn
    this->build("watch_all = true\nignore = [\"noisy\"]\nrate_hz = 10.0\n[ports.inputs.states]\ntopic = \"/*/state\"\n");
    ASSERT_NE(this->node->wildcardPort(), nullptr);
    this->alive = {"alpha", "beta", "gamma", "delta", "noisy", "safety_watchdog"};
    const std::vector<NodeState> all{stateOf("alpha"), stateOf("beta"), stateOf("gamma"), stateOf("delta"), stateOf("noisy"), stateOf("safety_watchdog")};
    for (int i = 0; i < 30; ++i) {
        this->tick(all);
    }
    ASSERT_FALSE(this->node->locked());

    // a node of the wildcard that is degraded; the ignored one, and the watchdog's own state, are not counted
    auto with = [&](const std::string& who, uint8_t state) {
        std::vector<NodeState> report = all;
        for (NodeState& s : report) {
            if (s.node == who) {
                s.state = state;
            }
        }
        return report;
    };
    for (int i = 0; i < 12; ++i) {
        this->tick(with("noisy", NodeState::DEGRADED));
    }
    EXPECT_FALSE(this->node->locked());
    for (int i = 0; i < 12; ++i) {
        this->tick(with("safety_watchdog", NodeState::DEGRADED));
    }
    EXPECT_FALSE(this->node->locked());
    for (int i = 0; i < 12 && !this->node->locked(); ++i) {
        this->tick(with("gamma", NodeState::DEGRADED));
    }
    EXPECT_TRUE(this->node->locked());
    EXPECT_EQ(this->node->problems().at(0), "gamma is DEGRADED");

    // healthy again, then a node of the wildcard goes silent (delta says nothing more)
    for (int i = 0; i < 40; ++i) {
        this->tick(all);
    }
    ASSERT_FALSE(this->node->locked());
    const std::vector<NodeState> without_delta{stateOf("alpha"), stateOf("beta"), stateOf("gamma"), stateOf("noisy")};
    for (int i = 0; i < 25; ++i) {
        this->tick(without_delta);
    }
    EXPECT_FALSE(this->node->locked());  // 2.5 s: under the timeout
    for (int i = 0; i < 10; ++i) {
        this->tick(without_delta);
    }
    EXPECT_TRUE(this->node->locked());
    EXPECT_EQ(this->node->problems().at(0).rfind("delta has been silent for", 0), 0U);
}

TEST_F(SafetyWatchdogStep, TheLockIsSentInEveryStep)
{
    for (int i = 0; i < 5; ++i) {
        this->tick(this->healthy());
        EXPECT_EQ(this->harness->sent(this->node->lock).size(), 1U);
    }
}

TEST_F(SafetyWatchdogStep, ARefusedConfigurationThrowsAtTheStart)
{
    EXPECT_THROW(this->build("watch = []\n"), hypha::ConfigError);
    EXPECT_THROW(this->build("watch = [\"alpha\", \"alpha\"]\n"), hypha::ConfigError);
    EXPECT_THROW(this->build("state_timeout_s = 0.0\n"), hypha::ConfigError);
}

TEST(SafetyWatchdogShippedConfig, ItIsReadByTheNode)
{
    hypha::ConfigContext configuration(SAFETY_WATCHDOG_SHIPPED_CONFIG);
    SafetyWatchdog node;
    EXPECT_NE(node.statePort("amcl"), nullptr);
    EXPECT_NE(node.statePort("move_base"), nullptr);
    EXPECT_EQ(node.wildcardPort(), nullptr);
}

}  // namespace
