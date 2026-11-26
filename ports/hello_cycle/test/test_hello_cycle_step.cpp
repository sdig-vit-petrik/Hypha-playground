// The step without a bus: hypha::testing::StepHarness runs HelloCycle::step() on the input
// the test sets. The parameter file is the one of this test (hello_cycle_test.toml).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "hello_cycle/hello_cycle.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace {

using hypha::Time;
using hello_cycle::HelloCycle;
using Float64 = HelloCycle::Float64;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;  // 20 s
constexpr int64_t kSilenceLimit = 200 * kMilli;  // silence_ms of the input

/// The CycleTime of a step at @p nanos.
hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

class HelloCycleStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(HELLO_CYCLE_TEST_CONFIG);
        this->node = std::make_unique<HelloCycle>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
    }

    /// Runs one step at @p nanos and returns what it sent.
    std::vector<Float64> stepOnce(int64_t nanos)
    {
        this->harness->step(*this->node, stepAt(nanos));
        return this->harness->sent(this->node->output);
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<HelloCycle>                  node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

TEST_F(HelloCycleStep, AUsableInputIsSentMultipliedByTheGain)
{
    this->harness->deliver(this->node->input, Float64{3.0}, Time::fromNanos(kStart));
    const std::vector<Float64> sent = this->stepOnce(kStart + 10 * kMilli);
    EXPECT_EQ(this->node->input.verdict(), hypha::InputVerdict::Usable);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_DOUBLE_EQ(sent.front().data, 6.0);  // 3.0 * gain 2.0
}

TEST_F(HelloCycleStep, AnInputThatNeverArrivedSendsNothing)
{
    this->harness->setNeverArrived(this->node->input);
    const std::vector<Float64> sent = this->stepOnce(kStart);
    EXPECT_EQ(this->node->input.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_TRUE(sent.empty());
}

TEST_F(HelloCycleStep, AStaleInputSendsNothingOnceItsLimitHasPassed)
{
    this->harness->deliver(this->node->input, Float64{3.0}, Time::fromNanos(kStart));
    EXPECT_EQ(this->stepOnce(kStart + kSilenceLimit).size(), 1U);  // at the limit: usable
    EXPECT_TRUE(this->stepOnce(kStart + kSilenceLimit + 1).empty());
    EXPECT_EQ(this->node->input.verdict(), hypha::InputVerdict::Stale);
}
