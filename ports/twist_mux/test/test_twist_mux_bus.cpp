// The upstream rostest system_blackbox, on the bus: the node runs in this process with the
// test parameter file, and its publishers repeat their messages at the rates of
// rate_publishers.py. The lock /lock_1 publishes false at 20 Hz, as in system.test.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "twist_mux/twist_mux.h"

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace {

using geometry_msgs::Twist;
using namespace hypha::literals;
using std::chrono::milliseconds;
using std::chrono::steady_clock;
using std_msgs::Bool;
using twist_mux::TwistMux;

const std::vector<std::string> kVelocities{"input1", "input2", "input3"};
const std::vector<std::string> kLocks{"emergency_255", "emergency_10"};

Twist twist(double x, double r = 0.0)
{
    Twist message;
    message.linear.x = x;
    message.angular.z = r;
    return message;
}

/// Received twists, in order.
struct Collect
{
    std::vector<Twist>* received;

    void operator()(const hypha::testing::Subscriber<Twist>::ConstPtr& message) const
    {
        this->received->push_back(*message);
    }
};

/// A publisher that repeats its message every period while it is on (rate_publishers.py).
template <typename M>
class Repeated
{
  public:
    Repeated(hypha::testing::Publisher<M> publisher, M message)
        : publisher_(std::move(publisher)), message_(std::move(message))
    {
    }

    void setPeriod(milliseconds period)
    {
        this->period_ = period;
    }

    void publishIfDue(steady_clock::time_point now)
    {
        if (this->period_.count() > 0 && now >= this->due_) {
            static_cast<void>(this->publisher_.publish(this->message_));
            this->due_ = now + this->period_;
        }
    }

    void setMessage(M message)
    {
        this->message_ = std::move(message);
    }

  private:
    hypha::testing::Publisher<M>   publisher_;
    M                     message_;
    milliseconds          period_{0};  // 0: off
    steady_clock::time_point due_{};
};

class TwistMuxBus : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->node.emplace("twist_mux_bus", TWIST_MUX_TEST_CONFIG);
        this->mux = std::make_unique<TwistMux>(kVelocities, kLocks);
        const auto started = this->mux->start();
        ASSERT_TRUE(started.has_value()) << started.error();
        this->vel1.emplace(this->node->advertise<Twist>(hypha::Topic{"/vel_1"}), Twist{});
        this->vel3.emplace(this->node->advertise<Twist>(hypha::Topic{"/vel_3"}), Twist{});
        this->lock1.emplace(this->node->advertise<Bool>(hypha::Topic{"/lock_1"}), Bool{});
        this->lock1->setPeriod(milliseconds(50));  // emergency_255_false_publisher: -r 20
        this->output.emplace(
            this->node->subscribe<Twist>(hypha::Topic{"/cmd_vel_out"}, Collect{&this->forwarded})
        );
    }

    void TearDown() override
    {
        this->output.reset();
        this->lock1.reset();
        this->vel3.reset();
        this->vel1.reset();
        this->mux.reset();
        this->node.reset();
    }

    /// Runs the node for @p span, publishing the repeated messages when they are due.
    void run(milliseconds span)
    {
        const steady_clock::time_point end = steady_clock::now() + span;
        while (steady_clock::now() < end) {
            const steady_clock::time_point now = steady_clock::now();
            this->vel1->publishIfDue(now);
            this->vel3->publishIfDue(now);
            this->lock1->publishIfDue(now);
            ASSERT_TRUE(this->node->runFor(1_ms).ok());
        }
    }

    std::optional<hypha::testing::Bus>                   node;
    std::unique_ptr<TwistMux>                    mux;
    std::optional<Repeated<Twist>>               vel1;
    std::optional<Repeated<Twist>>               vel3;
    std::optional<Repeated<Bool>>                lock1;
    std::optional<hypha::testing::Subscriber<Twist>>      output;
    std::vector<Twist>                           forwarded;
};

}  // namespace

// The upstream test_empty: twist_mux publishes nothing without an input.
TEST_F(TwistMuxBus, NothingIsPublishedWithoutAnInput)
{
    this->run(milliseconds(600));
    EXPECT_TRUE(this->forwarded.empty());
}

// The upstream test_basic: input1 at 5 Hz, and the twist comes out as it went in.
TEST_F(TwistMuxBus, ABasicInputIsPublishedAsItIs)
{
    this->vel1->setMessage(twist(2.0));
    this->vel1->setPeriod(milliseconds(200));
    this->run(milliseconds(600));
    ASSERT_FALSE(this->forwarded.empty());
    for (const Twist& message : this->forwarded) {
        EXPECT_DOUBLE_EQ(message.linear.x, 2.0);
        EXPECT_DOUBLE_EQ(message.angular.z, 0.0);
    }
}

// The upstream test_basic_with_priorities: input3 (priority 10) takes over from input1
// (priority 5), and when it stops, input1 is published again.
TEST_F(TwistMuxBus, AHigherInputTakesOverAndFallsBack)
{
    this->vel1->setMessage(twist(2.0));
    this->vel1->setPeriod(milliseconds(200));
    this->run(milliseconds(300));
    ASSERT_FALSE(this->forwarded.empty());
    EXPECT_DOUBLE_EQ(this->forwarded.back().linear.x, 2.0);

    this->vel3->setMessage(twist(0.0, 1.0));
    this->vel3->setPeriod(milliseconds(100));
    this->run(milliseconds(300));
    ASSERT_FALSE(this->forwarded.empty());
    EXPECT_DOUBLE_EQ(this->forwarded.back().linear.x, 0.0);
    EXPECT_DOUBLE_EQ(this->forwarded.back().angular.z, 1.0);

    // input3 stopped; its silence_ms is 300 ms, so input1 is published again.
    this->vel3->setPeriod(milliseconds(0));
    this->forwarded.clear();
    this->run(milliseconds(500));
    ASSERT_FALSE(this->forwarded.empty());
    EXPECT_DOUBLE_EQ(this->forwarded.back().linear.x, 2.0);
    EXPECT_DOUBLE_EQ(this->forwarded.back().angular.z, 0.0);
}
