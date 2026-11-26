// The step of ImuFilterRos without a bus: hypha::testing::StepHarness runs ImuFilterRos::step()
// on the IMU messages the test sets. The parameter file is this test's (imu_filter_madgwick_test.toml).

#include <hypha/hypha.h>
#include <hypha/message_stamp.h>
#include <hypha/testing.h>

#include "imu_filter_madgwick/imu_filter_ros.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace {

using hypha::Time;
using ImuMsg = sensor_msgs::Imu;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;      // 20 s
constexpr int64_t kSilenceLimit = 200 * kMilli;  // silence_ms of the IMU input

/// An IMU message stamped @p nanos, at rest with gravity along +z (ENU: the device is level).
ImuMsg restingImu(int64_t nanos)
{
    ImuMsg imu;
    imu.header.stamp = hypha::toRosTime(Time::fromNanos(nanos));
    imu.header.frame_id = "imu_link";
    imu.linear_acceleration.z = 9.81;
    return imu;
}

/// The CycleTime of a step at @p nanos.
hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

class ImuFilterRosStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        // The constructor reads the clock; simulated time keeps it at the test's start.
        ASSERT_TRUE(hypha::enableSimTime(Time::fromNanos(kStart)));
        this->configuration = std::make_unique<hypha::ConfigContext>(IMU_FILTER_TEST_CONFIG);
        this->node = std::make_unique<ImuFilterRos>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
        EXPECT_TRUE(hypha::disableSimTime());
    }

    /// Runs one step at @p nanos and returns the IMU messages it sent.
    std::vector<ImuMsg> stepOnce(int64_t nanos)
    {
        EXPECT_TRUE(hypha::setSimTime(Time::fromNanos(nanos)));
        this->harness->step(*this->node, stepAt(nanos));
        return this->harness->sent(this->node->imu_filtered);
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<ImuFilterRos>                node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

TEST_F(ImuFilterRosStep, AUsableImuMessageIsFilteredAndSent)
{
    this->harness->deliver(this->node->imu_raw, {restingImu(kStart)}, Time::fromNanos(kStart));
    const std::vector<ImuMsg> sent = this->stepOnce(kStart + 10 * kMilli);
    EXPECT_EQ(this->node->imu_raw.verdict(), hypha::InputVerdict::Usable);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent.front().header.frame_id, "imu_link");
    const auto& q = sent.front().orientation;
    EXPECT_NEAR(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z, 1.0, 1e-6);
}

TEST_F(ImuFilterRosStep, AStaleImuSendsNothing)
{
    this->harness->deliver(this->node->imu_raw, {restingImu(kStart)}, Time::fromNanos(kStart));
    EXPECT_EQ(this->stepOnce(kStart + kSilenceLimit).size(), 1U);  // at the limit: usable
    EXPECT_TRUE(this->stepOnce(kStart + kSilenceLimit + 1 * kMilli).empty());
    this->harness->setStale(this->node->imu_raw);
    EXPECT_TRUE(this->stepOnce(kStart + 2 * kSilenceLimit).empty());
    EXPECT_EQ(this->node->imu_raw.verdict(), hypha::InputVerdict::Stale);
}

TEST_F(ImuFilterRosStep, AnImuThatNeverArrivedSendsNothing)
{
    this->harness->setNeverArrived(this->node->imu_raw);
    EXPECT_TRUE(this->stepOnce(kStart).empty());
    EXPECT_EQ(this->node->imu_raw.verdict(), hypha::InputVerdict::NeverArrived);
}

TEST_F(ImuFilterRosStep, FreeFallBeforeTheFilterStartsSendsNothing)
{
    ImuMsg weightless = restingImu(kStart);
    weightless.linear_acceleration.z = 0.0;
    this->harness->deliver(this->node->imu_raw, {weightless}, Time::fromNanos(kStart));
    EXPECT_TRUE(this->stepOnce(kStart + 10 * kMilli).empty());
}

TEST_F(ImuFilterRosStep, AStampThatIsNoTimeSendsNothing)
{
    ImuMsg broken = restingImu(kStart);
    broken.header.stamp.nsecs = 1'000'000'000U;  // one second or more: not a time
    this->harness->deliver(this->node->imu_raw, {broken}, Time::fromNanos(kStart));
    EXPECT_TRUE(this->stepOnce(kStart + 10 * kMilli).empty());
}
