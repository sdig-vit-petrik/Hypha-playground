// The watchdog and twist_mux on the bus. The test process hosts twist_mux, and the fake nodes whose
// `~/state` is watched (alpha and beta say it ten times a second here, once a second in a node); the
// watchdog is the installed binary, in a process of its own, as it runs on a robot. A velocity command
// goes to twist_mux, which forwards it unless its lock `safety` (the watchdog's /safety_lock) is set. A
// node that degrades or goes silent, or a watchdog that dies, stops the velocity. twist_mux's own
// state and wiring are read in the process (hypha::nodeState(), hypha::introspect()): they are what
// the watchdog reads of a node on the bus.

#include <hypha/hypha.h>

#include "twist_mux/twist_mux.h"

#include <gtest/gtest.h>
#include <spawn.h>
#include <signal.h>
#include <sys/wait.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <vector>

extern char** environ;

namespace {

using namespace hypha::literals;
using hypha_msgs::NodeState;
using std::chrono::milliseconds;
using std::chrono::steady_clock;
using twist_mux::TwistMux;

class SafetyWatchdogBus : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->node.emplace("twist_mux_bus", SAFETY_WATCHDOG_BUS_CONFIG);
        this->alpha.emplace(this->node->advertise<NodeState>(hypha::Topic{"/alpha/state"}));
        this->beta.emplace(this->node->advertise<NodeState>(hypha::Topic{"/beta/state"}));
        this->velocity.emplace(this->node->advertise<geometry_msgs::Twist>(hypha::Topic{"/nav_vel"}));
        this->forwardedSubscriber.emplace(this->node->subscribe<geometry_msgs::Twist>(
            hypha::Topic{"/cmd_vel_out"},
            [this](const hypha::Subscriber<geometry_msgs::Twist>::ConstPtr& message) {
                this->forwarded.push_back(*message);
            }));
        this->lockSubscriber.emplace(this->node->subscribe<std_msgs::Bool>(
            hypha::Topic{"/safety_lock"},
            [this](const hypha::Subscriber<std_msgs::Bool>::ConstPtr& message) { this->lockValue = message->data; }));

        this->mux = std::make_unique<TwistMux>(std::vector<std::string>{"navigation"}, std::vector<std::string>{});  // the lock `safety` is made by the table of the parameter file
        const auto muxStarted = this->mux->start(*this->node);
        ASSERT_TRUE(muxStarted.has_value()) << muxStarted.error();
        this->startWatchdog();
    }

    /// The watchdog process: the installed binary with the parameter file of the test.
    void startWatchdog()
    {
        char* const arguments[] = {const_cast<char*>(SAFETY_WATCHDOG_EXE), const_cast<char*>(SAFETY_WATCHDOG_PROCESS_CONFIG), nullptr};
        ASSERT_EQ(::posix_spawn(&this->child, SAFETY_WATCHDOG_EXE, nullptr, nullptr, arguments, environ), 0);
    }

    void stopWatchdog()
    {
        if (this->child > 0) {
            ::kill(this->child, SIGKILL);
            int status = 0;
            ::waitpid(this->child, &status, 0);
            this->child = 0;
        }
    }

    void TearDown() override
    {
        this->lockSubscriber.reset();
        this->forwardedSubscriber.reset();
        this->velocity.reset();
        this->beta.reset();
        this->alpha.reset();
        this->stopWatchdog();
        this->mux.reset();
        this->node.reset();
    }

    /// The verdict of twist_mux's required input on @p topic, as its own `~/state` judges it now.
    static std::optional<uint8_t> verdictOf(const NodeState& state, const std::string& topic)
    {
        for (const hypha_msgs::RequiredInput& input : state.inputs) {
            if (input.topic == topic) {
                return input.verdict;
            }
        }
        return std::nullopt;
    }

    NodeState stateOf(const std::string& name, uint8_t state) const
    {
        NodeState message;
        message.node = name;
        message.state = state;
        return message;
    }

    /// Runs for @p span: alpha and beta say their state every 100 ms (a silent one does not), and a
    /// velocity command goes out every 100 ms.
    void run(milliseconds span)
    {
        const steady_clock::time_point end = steady_clock::now() + span;
        steady_clock::time_point next = steady_clock::now();
        while (steady_clock::now() < end) {
            if (steady_clock::now() >= next) {
                next += milliseconds(100);
                if (this->alphaSays) {
                    ASSERT_TRUE(this->alpha->publish(this->stateOf("alpha", this->alphaState)));
                }
                if (this->betaSays) {
                    ASSERT_TRUE(this->beta->publish(this->stateOf("beta", NodeState::INPUTS_USABLE)));
                }
                geometry_msgs::Twist twist;
                twist.linear.x = 0.2;
                ASSERT_TRUE(this->velocity->publish(twist));
            }
            ASSERT_TRUE(this->node->runFor(1_ms).ok());
        }
    }

    /// Whether a velocity came out in the last @p span.
    bool flows(milliseconds span)
    {
        this->forwarded.clear();
        this->run(span);
        return !this->forwarded.empty();
    }

    std::optional<hypha::Node>                                  node;
    std::unique_ptr<TwistMux>                                   mux;
    pid_t                                                       child{0};
    std::optional<hypha::Publisher<NodeState>>                  alpha;
    std::optional<hypha::Publisher<NodeState>>                  beta;
    std::optional<hypha::Publisher<geometry_msgs::Twist>>       velocity;
    std::optional<hypha::Subscriber<geometry_msgs::Twist>>      forwardedSubscriber;
    std::optional<hypha::Subscriber<std_msgs::Bool>>            lockSubscriber;
    std::vector<geometry_msgs::Twist>                           forwarded;
    std::optional<bool>                                         lockValue;
    bool                                                        alphaSays{true};
    bool                                                        betaSays{true};
    uint8_t                                                     alphaState{NodeState::INPUTS_USABLE};
};

}  // namespace

// Healthy nodes: the lock is off after release_after_s, and the velocity flows through twist_mux.
TEST_F(SafetyWatchdogBus, TwistMuxForwardsTheVelocityWhileTheWatchedNodesAreHealthy)
{
    this->run(milliseconds(3000));
    ASSERT_TRUE(this->lockValue.has_value());
    EXPECT_FALSE(*this->lockValue);
    EXPECT_TRUE(this->flows(milliseconds(400)));

    // the lock that the table [ports.inputs.safety] makes: a required input on /safety_lock with its silence limit
    const auto introspection = hypha::introspect();
    ASSERT_TRUE(introspection.has_value());
    const auto lock = std::ranges::find(introspection->input_bindings, std::string("/safety_lock"), &hypha_msgs::IntrospectedInput::topic);
    ASSERT_NE(lock, introspection->input_bindings.end());
    EXPECT_TRUE(lock->required);
    EXPECT_EQ(lock->mode, hypha_msgs::IntrospectedInput::MODE_LATEST);
    EXPECT_EQ(lock->silence_nanos, 500'000'000U);
    EXPECT_TRUE(std::ranges::any_of(introspection->publishers, [](const hypha_msgs::IntrospectedEndpoint& endpoint) {
        return endpoint.topic == "/cmd_vel_out";
    }));

    const auto state = hypha::nodeState();
    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->state, NodeState::INPUTS_USABLE);
    EXPECT_EQ(verdictOf(*state, "/safety_lock"), hypha_msgs::RequiredInput::USABLE);

    // the watchdog process's own manifest (~/introspection, latched): it reads the state of each watched node and
    // sends the lock
    std::optional<hypha_msgs::NodeIntrospection> manifest;
    const auto manifestSubscriber = this->node->subscribe<hypha_msgs::NodeIntrospection>(
        hypha::Topic{"/safety_watchdog/introspection"},
        [&manifest](const hypha::Subscriber<hypha_msgs::NodeIntrospection>::ConstPtr& message) { manifest = *message; });
    for (int turn = 0; turn < 200 && !manifest.has_value(); ++turn) {
        ASSERT_TRUE(this->node->runFor(10_ms).ok());
    }
    ASSERT_TRUE(manifest.has_value()) << "no manifest from the watchdog";
    const auto has = [](const std::vector<hypha_msgs::IntrospectedEndpoint>& endpoints, const std::string& topic) {
        return std::ranges::any_of(endpoints, [&topic](const hypha_msgs::IntrospectedEndpoint& endpoint) { return endpoint.topic == topic; });
    };
    EXPECT_EQ(manifest->pid, static_cast<int32_t>(this->child));
    EXPECT_TRUE(has(manifest->subscribers, "/alpha/state"));
    EXPECT_TRUE(has(manifest->subscribers, "/beta/state"));
    EXPECT_TRUE(has(manifest->publishers, "/safety_lock"));
}

// A node that degrades locks twist_mux: no velocity passes, until it is healthy again and the lock is released.
TEST_F(SafetyWatchdogBus, ADegradedNodeStopsTheVelocityUntilItIsHealthyAgain)
{
    this->run(milliseconds(3000));
    ASSERT_TRUE(this->flows(milliseconds(300)));

    this->alphaState = NodeState::DEGRADED;
    this->run(milliseconds(500));
    ASSERT_TRUE(this->lockValue.has_value());
    EXPECT_TRUE(*this->lockValue);
    EXPECT_FALSE(this->flows(milliseconds(500)));

    this->alphaState = NodeState::INPUTS_USABLE;
    this->run(milliseconds(3000));  // release_after_s of the test file is 0.5 s
    EXPECT_FALSE(*this->lockValue);
    EXPECT_TRUE(this->flows(milliseconds(400)));
}

// A node that stops publishing its state is gone after state_timeout_s.
TEST_F(SafetyWatchdogBus, ANodeThatGoesSilentStopsTheVelocity)
{
    this->run(milliseconds(3000));
    ASSERT_TRUE(this->flows(milliseconds(300)));
    this->betaSays = false;
    this->run(milliseconds(1200));  // state_timeout_s of the test file is 0.6 s
    EXPECT_TRUE(*this->lockValue);
    EXPECT_FALSE(this->flows(milliseconds(400)));
}

// The lock of twist_mux expires (silence_ms) and an expired lock is a locked one: a watchdog that dies
// stops the robot too.
TEST_F(SafetyWatchdogBus, ADeadWatchdogStopsTheVelocityBecauseTheLockExpires)
{
    this->run(milliseconds(3000));
    ASSERT_TRUE(this->flows(milliseconds(300)));
    this->stopWatchdog();
    this->run(milliseconds(800));  // the lock input of the test file expires in 500 ms
    EXPECT_FALSE(this->flows(milliseconds(400)));

    // twist_mux's own state says why: its lock input is stale
    const auto state = hypha::nodeState();
    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->state, NodeState::DEGRADED);
    EXPECT_EQ(verdictOf(*state, "/safety_lock"), hypha_msgs::RequiredInput::STALE);
}
