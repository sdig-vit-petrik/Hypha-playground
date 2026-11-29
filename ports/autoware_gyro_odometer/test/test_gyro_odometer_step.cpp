// The step without a bus: hypha::testing::StepHarness runs GyroOdometerNode::step() on the vehicle twists, the IMU samples
// and the transforms the test delivers. The parameter file is the shipped config/autoware_gyro_odometer.toml.

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_gyro_odometer/gyro_odometer_node.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

namespace {

using autoware_gyro_odometer::GyroOdometerNode;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

hypha_msgs::RosTime stamp(double seconds)
{
    return hypha::rosTimeFromSeconds(seconds);
}

geometry_msgs::TwistWithCovarianceStamped vehicleTwist(double seconds, double linear_x)
{
    geometry_msgs::TwistWithCovarianceStamped message;
    message.header.stamp = stamp(seconds);
    message.header.frame_id = "base_link";
    message.twist.twist.linear.x = linear_x;
    message.twist.covariance[0] = 0.04;
    return message;
}

sensor_msgs::Imu imu(double seconds, const char* frame, double wx, double wy, double wz)
{
    sensor_msgs::Imu message;
    message.header.stamp = stamp(seconds);
    message.header.frame_id = frame;
    message.angular_velocity.x = wx;
    message.angular_velocity.y = wy;
    message.angular_velocity.z = wz;
    message.angular_velocity_covariance = {0.01, 0, 0, 0, 0.02, 0, 0, 0, 0.03};
    return message;
}

geometry_msgs::TransformStamped rotation(const std::string& parent, const std::string& child, double yaw)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.rotation.z = std::sin(yaw / 2.0);
    transform.transform.rotation.w = std::cos(yaw / 2.0);
    return transform;
}

struct Rig
{
    Rig() : configuration(GYRO_ODOMETER_TEST_CONFIG), node(), harness(node) {}

    void deliver(const geometry_msgs::TwistWithCovarianceStamped& twist, const sensor_msgs::Imu& sample, int64_t at)
    {
        harness.deliver(node.vehicle_twist, std::vector<geometry_msgs::TwistWithCovarianceStamped>{twist}, Time::fromNanos(at));
        harness.deliver(node.imu, std::vector<sensor_msgs::Imu>{sample}, Time::fromNanos(at));
        harness.step(node, stepAt(at + 10 * kMilli));
    }

    /// Two pairs, 10 ms apart: the first twist comes before any IMU sample and is dropped, as upstream's
    /// concat_gyro_and_odometer drops it; the second pair is fused.
    void deliverTwice(double linear_x, const char* frame, double wx, double wy, double wz)
    {
        deliver(vehicleTwist(20.0, linear_x), imu(20.0, frame, wx, wy, wz), kStart);
        deliver(vehicleTwist(20.01, linear_x), imu(20.01, frame, wx, wy, wz), kStart + 10 * kMilli);
    }

    hypha::ConfigContext        configuration;
    GyroOdometerNode            node;
    hypha::testing::StepHarness harness;
};

}  // namespace

TEST(GyroOdometerStep, ATwistAndAnImuInTheOutputFrameAreFused)
{
    Rig rig;
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {rotation("imu_link", "base_link", 0.0)});
    rig.deliverTwice(2.0, "imu_link", 0.0, 0.0, 0.3);
    EXPECT_TRUE(rig.node.imuTransformed());

    const auto raw = rig.harness.sent(rig.node.twist_with_covariance_raw);
    ASSERT_EQ(raw.size(), 1U);
    EXPECT_DOUBLE_EQ(raw[0].twist.twist.linear.x, 2.0);
    EXPECT_NEAR(raw[0].twist.twist.angular.z, 0.3, 1e-12);
    EXPECT_EQ(raw[0].header.frame_id, "base_link");
    // the covariance of the angular velocity is the largest variance on the diagonal (upstream's transform_covariance)
    EXPECT_GT(raw[0].twist.covariance[35], 0.0);
    EXPECT_TRUE(rig.node.imuTransformed());
    EXPECT_EQ(rig.harness.sent(rig.node.twist_raw).size(), 1U);
    EXPECT_EQ(rig.harness.sent(rig.node.twist).size(), 1U);
    EXPECT_EQ(rig.harness.sent(rig.node.twist_with_covariance).size(), 1U);
}

TEST(GyroOdometerStep, AStandingVehicleHasNoAngularVelocityInTheCompensatedTwist)
{
    Rig rig;
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {rotation("imu_link", "base_link", 0.0)});
    rig.deliverTwice(0.0, "imu_link", 0.0, 0.0, 0.005);

    const auto compensated = rig.harness.sent(rig.node.twist);
    const auto raw = rig.harness.sent(rig.node.twist_raw);
    ASSERT_EQ(compensated.size(), 1U);
    ASSERT_EQ(raw.size(), 1U);
    EXPECT_DOUBLE_EQ(compensated[0].twist.angular.z, 0.0);
    EXPECT_NEAR(raw[0].twist.angular.z, 0.005, 1e-12);
}

TEST(GyroOdometerStep, WithoutTheTransformOfTheImuNothingIsFusedAndTheDiagnosticsSayWhy)
{
    Rig rig;
    rig.deliverTwice(2.0, "imu_link", 0.0, 0.0, 0.3);
    EXPECT_TRUE(rig.harness.sent(rig.node.twist_with_covariance_raw).empty());
    EXPECT_FALSE(rig.node.imuTransformed());

    // the diagnostics leave once the period (0.1 s) has passed
    int level = -1;
    std::string message;
    for (int i = 1; i <= 30; ++i) {
        rig.harness.step(rig.node, stepAt(kStart + 10 * kMilli + i * 10 * kMilli));
        for (const auto& array : rig.harness.sent(rig.node.diagnostics)) {
            for (const auto& status : array.status) {
                level = status.level;
                message = status.message;
            }
        }
    }
    EXPECT_EQ(level, diagnostic_msgs::DiagnosticStatus::ERROR);
    EXPECT_NE(message.find("Please publish TF from base_link to frame of IMU."), std::string::npos) << message;
}

TEST(GyroOdometerStep, TheImuIsRotatedByTheTransformAsUpstreamAppliesIt)
{
    Rig rig;
    // upstream looks the transform up as (imu frame, output frame) and rotates the angular velocity by it
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {rotation("imu_link", "base_link", M_PI / 2.0)});
    rig.deliverTwice(1.0, "imu_link", 1.0, 0.0, 0.0);
    const auto raw = rig.harness.sent(rig.node.twist_raw);
    ASSERT_EQ(raw.size(), 1U);
    EXPECT_NEAR(std::hypot(raw[0].twist.angular.x, raw[0].twist.angular.y), 1.0, 1e-9);
    EXPECT_NEAR(raw[0].twist.angular.x, 0.0, 1e-9);   // the x axis turned a quarter
    EXPECT_NEAR(raw[0].twist.angular.y, 1.0, 1e-9);   // tf2::doTransform of the vector by the transform as looked up
}
