// The step without a bus: hypha::testing::StepHarness runs TwistMux::step() on the inputs
// the test sets. The parameter file is the one of this test (twist_mux_test.toml), the
// values of the upstream system_config.yaml.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "twist_mux/twist_mux.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace {

using geometry_msgs::Twist;
using hypha::Time;
using std_msgs::Bool;
using twist_mux::TwistMux;

constexpr int64_t kMilli = 1'000'000;
// 10 h: a sample sent an hour and more before now still has a positive send time (the step
// harness reads a send time before its epoch as 0)
constexpr int64_t kNow = 36'000'000 * kMilli;

const std::vector<std::string> kVelocities{"input1", "input2", "input3"};
const std::vector<std::string> kLocks{"emergency_255", "emergency_10"};

Twist twist(double x)
{
    Twist message;
    message.linear.x = x;
    return message;
}

/// A lock that is engaged: its message says true.
Bool engaged()
{
    Bool message;
    message.data = true;
    return message;
}

/// A time @p millis before the step.
Time before(int64_t millis)
{
    return Time::fromNanos(kNow - millis * kMilli);
}

/// The CycleTime of a step at @p nanos.
hypha::CycleTime at(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    return time;
}

/// The x of each twist the last step sent.
std::vector<double> sentX(const hypha::testing::StepHarness& harness, const TwistMux& mux)
{
    std::vector<double> xs;
    for (const Twist& message : harness.sent(mux.cmd_vel_out)) {
        xs.push_back(message.linear.x);
    }
    return xs;
}

class TwistMuxStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(TWIST_MUX_TEST_CONFIG);
        this->mux = std::make_unique<TwistMux>(kVelocities, kLocks);
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->mux);
        // The locks that hold nothing: emergency_255 usable and open, emergency_10 never sent.
        this->harness->set(this->mux->lock("emergency_255").port, Bool{});
        this->harness->setNeverArrived(this->mux->lock("emergency_10").port);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->mux.reset();
        this->configuration.reset();
    }

    /// Runs one step at the step time and returns the x of what it sent.
    std::vector<double> stepNow()
    {
        this->harness->step(*this->mux, at(kNow));
        return sentX(*this->harness, *this->mux);
    }

    /// Velocity @p name received @p x sent @p ms ago; the step fires it.
    void fire(const std::string& name, double x, int64_t ms = 0)
    {
        this->harness->deliver(this->mux->velocity(name).port, {twist(x)}, before(ms));
    }

    /// Velocity @p name has its newest sample @p ms ago, and no sample for this step.
    void newest(const std::string& name, int64_t ms)
    {
        this->harness->deliver(this->mux->velocity(name).port, {}, before(ms));
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<TwistMux>                    mux;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

// The upstream test_empty: no input, nothing is published.
TEST_F(TwistMuxStep, NothingIsSentWithoutAnInput)
{
    this->harness->setNeverArrived(this->mux->velocity("input1").port);
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->harness->setNeverArrived(this->mux->velocity("input3").port);
    EXPECT_TRUE(this->stepNow().empty());
}

// The upstream test_basic: one usable input is forwarded, as it is sent. input3 never
// arrived, so it masks nothing.
TEST_F(TwistMuxStep, AUsableInputIsForwardedAsItIs)
{
    this->harness->setNeverArrived(this->mux->velocity("input3").port);
    this->fire("input1", 2.0);
    EXPECT_EQ(this->stepNow(), std::vector<double>{2.0});
    EXPECT_EQ(this->mux->velocity("input1").port.verdict(), hypha::InputVerdict::Usable);
}

// The upstream test_basic_with_priorities: a usable higher input suppresses a lower one;
// when it expires, the lower one is forwarded again.
TEST_F(TwistMuxStep, AUsableHigherInputSuppressesALowerOneUntilItExpires)
{
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->fire("input1", 2.0);
    EXPECT_EQ(this->stepNow(), std::vector<double>{2.0});

    // input3 (priority 10) is above input1 (priority 5).
    this->fire("input3", 1.0);
    EXPECT_EQ(this->stepNow(), std::vector<double>{1.0});

    this->fire("input1", 2.0);
    EXPECT_TRUE(this->stepNow().empty()) << "input3 is still usable and higher";

    // input3 stopped: its newest sample is older than its silence_ms (300 ms).
    this->newest("input3", 400);
    this->fire("input1", 2.0);
    EXPECT_EQ(this->stepNow(), std::vector<double>{2.0}) << "input3 expired";
}

// The sample of an input older than its silence_ms is refused, so it is not forwarded.
TEST_F(TwistMuxStep, AStaleSampleOfAnInputIsNotForwarded)
{
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->fire("input1", 2.0, 800);  // silence_ms of input1 is 700
    EXPECT_TRUE(this->stepNow().empty());
}

// An input that never arrived masks nothing (input3 above input1).
TEST_F(TwistMuxStep, ANeverArrivedHigherInputMasksNothing)
{
    this->harness->setNeverArrived(this->mux->velocity("input3").port);
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->fire("input1", 2.0);
    EXPECT_EQ(this->stepNow(), std::vector<double>{2.0});
}

// Two inputs usable at one instant: the one that fires is forwarded only when it is the
// higher, in either order of the two steps.
TEST_F(TwistMuxStep, ATieAtOneInstantForwardsOnlyTheHigher)
{
    for (const bool input3First : {false, true}) {
        this->harness->setNeverArrived(this->mux->velocity("input2").port);
        std::vector<double> forwarded;
        const auto         fireAndStep = [&](const std::string& firing, const std::string& other,
                                     double x) {
            this->newest(other, 0);
            this->fire(firing, x);
            const std::vector<double> sent = this->stepNow();
            forwarded.insert(forwarded.end(), sent.begin(), sent.end());
        };
        if (input3First) {
            fireAndStep("input3", "input1", 3.0);
            fireAndStep("input1", "input3", 1.0);
        } else {
            fireAndStep("input1", "input3", 1.0);
            fireAndStep("input3", "input1", 3.0);
        }
        EXPECT_EQ(forwarded, std::vector<double>{3.0}) << "input3 first: " << input3First;
        this->harness->setNeverArrived(this->mux->velocity("input1").port);
        this->harness->setNeverArrived(this->mux->velocity("input3").port);
    }
}

// The input with an hour of silence (timeout 0.0 in ROS) is usable after ten minutes.
TEST_F(TwistMuxStep, AnHourLimitInputIsUsableAfterTenMinutes)
{
    this->harness->setNeverArrived(this->mux->velocity("input1").port);
    this->harness->setNeverArrived(this->mux->velocity("input3").port);
    this->fire("input2", 4.0, 600'000);
    EXPECT_EQ(this->stepNow(), std::vector<double>{4.0});
    EXPECT_EQ(this->mux->velocity("input2").port.verdict(), hypha::InputVerdict::Usable);
}

// The same input is stale after its hour: its sample is refused.
TEST_F(TwistMuxStep, AnHourLimitInputIsStaleAfterAnHour)
{
    this->harness->setNeverArrived(this->mux->velocity("input1").port);
    this->harness->setNeverArrived(this->mux->velocity("input3").port);
    this->fire("input2", 4.0, 3'700'000);
    EXPECT_TRUE(this->stepNow().empty());
}

// A lock above a velocity's priority masks it.
TEST_F(TwistMuxStep, AHighLockMasksEveryVelocity)
{
    this->harness->set(this->mux->lock("emergency_255").port, engaged());
    this->harness->setNeverArrived(this->mux->velocity("input1").port);
    this->fire("input3", 1.0);
    EXPECT_TRUE(this->stepNow().empty());
}

// A lock masks only the velocities below its priority: emergency_10 (priority 10) masks
// input1 (5), not input3 (10).
TEST_F(TwistMuxStep, ALockMasksOnlyTheLowerPriorities)
{
    this->harness->set(this->mux->lock("emergency_10").port, engaged());
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->fire("input1", 2.0);
    EXPECT_TRUE(this->stepNow().empty()) << "input1 is below the lock";
    this->fire("input3", 1.0);
    EXPECT_EQ(this->stepNow(), std::vector<double>{1.0}) << "input3 is at the lock";
}

// A lock with a silence_ms that is stale counts as locked.
TEST_F(TwistMuxStep, AStaleExpiringLockCountsAsLocked)
{
    this->harness->setStale(this->mux->lock("emergency_255").port);
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->fire("input1", 2.0);
    EXPECT_TRUE(this->stepNow().empty());
}

// A lock with a silence_ms that never arrived counts as locked (ROS: timeout > 0, stamp 0).
TEST_F(TwistMuxStep, ANeverArrivedExpiringLockCountsAsLocked)
{
    this->harness->setNeverArrived(this->mux->lock("emergency_255").port);
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->fire("input1", 2.0);
    EXPECT_TRUE(this->stepNow().empty());
}

// A lock with no silence_ms (timeout 0.0 in ROS) never expires, and it is free before its
// first message.
TEST_F(TwistMuxStep, AnUntimedLockIsFreeUntilItsFirstMessage)
{
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->fire("input1", 2.0);
    EXPECT_EQ(this->mux->lock("emergency_10").port.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_EQ(this->stepNow(), std::vector<double>{2.0});
}

// An untimed lock holds its value while it is usable: true locks, false frees.
TEST_F(TwistMuxStep, AnUntimedLockHoldsItsValue)
{
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    this->harness->set(this->mux->lock("emergency_10").port, engaged());
    this->fire("input1", 2.0);
    EXPECT_TRUE(this->stepNow().empty());
    this->harness->set(this->mux->lock("emergency_10").port, Bool{});
    this->fire("input1", 2.0);
    EXPECT_EQ(this->stepNow(), std::vector<double>{2.0});
}

// A step with no sample on any input sends nothing (the fallback step).
TEST_F(TwistMuxStep, AFallbackStepSendsNothing)
{
    this->newest("input3", 100);
    this->newest("input1", 100);
    this->harness->setNeverArrived(this->mux->velocity("input2").port);
    EXPECT_TRUE(this->stepNow().empty());
}
