// The step without a bus: hypha::testing::StepHarness runs EkfLocalizerNode::step() on the initial pose, the pose and twist
// measurements, the service and the transforms the test delivers. Each step is one period of the filter (50 Hz): what
// upstream's timer callback does after the callbacks of its subscriptions. The parameter file is the shipped
// config/autoware_ekf_localizer.toml, a copy of it with a value changed for the cases that need it.

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <request_reply/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_ekf_localizer/ekf_localizer_node.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace {

using autoware_ekf_localizer::EkfLocalizerNode;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kPeriod = 20 * kMilli;   // predict_frequency = 50 Hz
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

// The shipped parameter file with the values of `replacements` ("key = " lines) set, written to the build directory.
std::string configWith(const std::string& name, const std::map<std::string, std::string>& replacements)
{
    std::ifstream shipped(EKF_TEST_CONFIG);
    std::stringstream text;
    text << shipped.rdbuf();
    std::string content = text.str();
    for (const auto& [key, value] : replacements) {
        const std::string prefix = key + " = ";
        const auto        begin = content.find("\n" + prefix);
        EXPECT_NE(begin, std::string::npos) << key;
        const auto end = content.find('\n', begin + 1);
        content.replace(begin + 1, end - begin - 1, prefix + value);
    }
    const std::filesystem::path path = std::filesystem::path(EKF_TEST_DIR) / (name + ".toml");
    std::ofstream(path) << content;
    return path.string();
}

geometry_msgs::PoseWithCovarianceStamped poseAt(int64_t nanos, const std::string& frame, double x, double y, double yaw,
                                                double variance = 0.01)
{
    geometry_msgs::PoseWithCovarianceStamped message;
    message.header.stamp = hypha::toRosTime(Time::fromNanos(nanos));
    message.header.frame_id = frame;
    message.pose.pose.position.x = x;
    message.pose.pose.position.y = y;
    message.pose.pose.orientation.z = std::sin(yaw / 2.0);
    message.pose.pose.orientation.w = std::cos(yaw / 2.0);
    for (const size_t index : {0U, 7U, 14U, 21U, 28U, 35U}) {
        message.pose.covariance[index] = variance;
    }
    return message;
}

geometry_msgs::TwistWithCovarianceStamped twistAt(int64_t nanos, double vx, double wz)
{
    geometry_msgs::TwistWithCovarianceStamped message;
    message.header.stamp = hypha::toRosTime(Time::fromNanos(nanos));
    message.header.frame_id = "base_link";
    message.twist.twist.linear.x = vx;
    message.twist.twist.angular.z = wz;
    message.twist.covariance[0] = 0.01;
    message.twist.covariance[35] = 0.01;
    return message;
}

geometry_msgs::TransformStamped transformOf(const std::string& parent, const std::string& child, double x)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.rotation.w = 1.0;
    return transform;
}

std_srvs::SetBool::Request flag(bool on)
{
    std_srvs::SetBool::Request request;
    request.data = on;
    return request;
}

double yawOf(const geometry_msgs::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

struct Rig
{
    explicit Rig(const std::string& config = EKF_TEST_CONFIG) : configuration(config), node(), harness(node) {}

    // One period: the messages given are delivered, the step runs, what it sent is kept.
    void tick(const std::optional<geometry_msgs::PoseWithCovarianceStamped>& initial = std::nullopt,
              const std::optional<geometry_msgs::PoseWithCovarianceStamped>& pose = std::nullopt,
              const std::optional<geometry_msgs::TwistWithCovarianceStamped>& twist = std::nullopt)
    {
        at += kPeriod;
        if (initial) {
            harness.deliver(node.initialpose, std::vector<geometry_msgs::PoseWithCovarianceStamped>{*initial}, Time::fromNanos(at));
        }
        if (pose) {
            harness.deliver(node.in_pose_with_covariance, std::vector<geometry_msgs::PoseWithCovarianceStamped>{*pose}, Time::fromNanos(at));
        }
        if (twist) {
            harness.deliver(node.in_twist_with_covariance, std::vector<geometry_msgs::TwistWithCovarianceStamped>{*twist}, Time::fromNanos(at));
        }
        harness.step(node, stepAt(at));
        collect();
    }

    void activate(bool on)
    {
        auto probe = request_reply::testing::request(harness, node.trigger_node, flag(on));
        at += kPeriod;
        harness.step(node, stepAt(at));
        collect();
        ASSERT_TRUE(probe.replied()) << probe.describe();
        EXPECT_TRUE(probe.response().success);
    }

    // The vehicle at x0 + vx * t, measured by a pose and a twist each period (the ones asked for).
    void drive(int steps, double x0, double vx, bool with_pose = true, bool with_twist = true)
    {
        for (int i = 0; i < steps; ++i) {
            const int64_t t = at + kPeriod;
            const double  elapsed = static_cast<double>(t - start) * 1e-9;
            tick(std::nullopt,
                 with_pose ? std::optional(poseAt(t, "map", x0 + vx * elapsed, 0.0, 0.0)) : std::nullopt,
                 with_twist ? std::optional(twistAt(t, vx, 0.0)) : std::nullopt);
        }
    }

    void collect()
    {
        for (const auto& m : harness.sent(node.ekf_pose)) { poses.push_back(m); }
        for (const auto& m : harness.sent(node.ekf_pose_with_covariance)) { pose_covs.push_back(m); }
        for (const auto& m : harness.sent(node.ekf_twist)) { twists.push_back(m); }
        for (const auto& m : harness.sent(node.ekf_odom)) { odoms.push_back(m); }
        for (const auto& m : harness.sent(node.tf)) { tfs.push_back(m); }
        for (const auto& m : harness.sent(node.diagnostics)) { diagnostics.push_back(m); }
        for (const auto& m : harness.sent(node.processing_time)) { processing.push_back(m); }
        for (const auto& m : harness.sent(node.estimated_yaw_bias)) { yaw_biases.push_back(m); }
    }

    int mainLevel() const
    {
        return diagnostics.empty() ? -1 : diagnostics.back().status.front().level;
    }

    int64_t                     at = kStart;
    int64_t                     start = kStart;
    hypha::ConfigContext        configuration;
    EkfLocalizerNode            node;
    hypha::testing::StepHarness harness;

    std::vector<geometry_msgs::PoseStamped>                poses;
    std::vector<geometry_msgs::PoseWithCovarianceStamped>  pose_covs;
    std::vector<geometry_msgs::TwistStamped>               twists;
    std::vector<nav_msgs::Odometry>                        odoms;
    std::vector<tf2_msgs::TFMessage>                       tfs;
    std::vector<diagnostic_msgs::DiagnosticArray>          diagnostics;
    std::vector<autoware_internal_debug_msgs::Float64Stamped> processing;
    std::vector<autoware_internal_debug_msgs::Float64Stamped> yaw_biases;
};

}  // namespace

TEST(EkfLocalizerStep, UntilItIsActivatedAndGivenAPoseNothingIsEstimatedAndTheDiagnosticsSayWhy)
{
    Rig rig;
    for (int i = 0; i < 5; ++i) {
        rig.tick(std::nullopt, poseAt(rig.at + kPeriod, "map", 1.0, 0.0, 0.0), twistAt(rig.at + kPeriod, 1.0, 0.0));
    }
    EXPECT_TRUE(rig.poses.empty());
    EXPECT_TRUE(rig.tfs.empty());
    ASSERT_FALSE(rig.diagnostics.empty());
    EXPECT_EQ(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::WARN);
    EXPECT_NE(rig.diagnostics.back().status.front().message.find("not activated"), std::string::npos);
    EXPECT_EQ(rig.diagnostics.back().status.front().name, "localization: ekf_localizer");

    // activated, but without an initial pose: an error, and still nothing is estimated
    rig.activate(true);
    rig.tick();
    EXPECT_TRUE(rig.poses.empty());
    EXPECT_EQ(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::ERROR);
}

TEST(EkfLocalizerStep, TheInitialPoseStartsTheFilterAtThatPoseAndEverythingIsSentEachPeriod)
{
    Rig rig;
    rig.activate(true);
    rig.tick(poseAt(rig.at + kPeriod, "map", 3.0, 4.0, 0.5, 0.1));
    ASSERT_EQ(rig.poses.size(), 1U);
    EXPECT_NEAR(rig.poses[0].pose.position.x, 3.0, 1e-9);
    EXPECT_NEAR(rig.poses[0].pose.position.y, 4.0, 1e-9);
    EXPECT_NEAR(yawOf(rig.poses[0].pose.orientation), 0.5, 1e-9);
    EXPECT_EQ(rig.poses[0].header.frame_id, "map");

    rig.tick();
    rig.tick();
    EXPECT_EQ(rig.poses.size(), 3U);
    EXPECT_EQ(rig.pose_covs.size(), 3U);
    EXPECT_EQ(rig.twists.size(), 3U);
    EXPECT_EQ(rig.odoms.size(), 3U);
    EXPECT_EQ(rig.tfs.size(), 3U);
    EXPECT_EQ(rig.processing.size(), 3U);
    EXPECT_EQ(rig.yaw_biases.size(), 3U);

    // the transform of the estimate: the pose frame to base_link, with the pose
    ASSERT_EQ(rig.tfs.back().transforms.size(), 1U);
    const auto& transform = rig.tfs.back().transforms[0];
    EXPECT_EQ(transform.header.frame_id, "map");
    EXPECT_EQ(transform.child_frame_id, "base_link");
    EXPECT_NEAR(transform.transform.translation.x, rig.poses.back().pose.position.x, 1e-12);
    EXPECT_NEAR(transform.transform.translation.y, rig.poses.back().pose.position.y, 1e-12);

    // standing still without measurements: the pose stays
    EXPECT_NEAR(rig.poses.back().pose.position.x, 3.0, 1e-6);
    // the estimate of the filter is as uncertain as the initial pose said, and a little more
    EXPECT_GE(rig.pose_covs.back().pose.covariance[0], 0.1 - 1e-9);
}

TEST(EkfLocalizerStep, TheInitialPoseOfAnotherFrameIsBroughtIntoThePoseFrameWithTheLatestTransform)
{
    Rig rig;
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {transformOf("map", "odom", 5.0)});
    rig.activate(true);
    rig.tick(poseAt(rig.at + kPeriod, "odom", 1.0, 0.0, 0.0, 0.1));
    ASSERT_EQ(rig.poses.size(), 1U);
    EXPECT_NEAR(rig.poses[0].pose.position.x, 6.0, 1e-9);   // x of odom, in map
    EXPECT_EQ(rig.poses[0].header.frame_id, "map");

    // a leading slash of a frame is erased, as upstream's get_transform_from_tf does
    Rig slashed;
    hypha::testing::deliverStatic(slashed.harness, slashed.node.transforms, {transformOf("map", "odom", 5.0)});
    slashed.activate(true);
    slashed.tick(poseAt(slashed.at + kPeriod, "/odom", 2.0, 0.0, 0.0, 0.1));
    ASSERT_EQ(slashed.poses.size(), 1U);
    EXPECT_NEAR(slashed.poses[0].pose.position.x, 7.0, 1e-9);
}

TEST(EkfLocalizerStep, AVehicleThatDrivesStraightIsFollowedByThePoseAndTheTwist)
{
    Rig rig;
    rig.activate(true);
    rig.start = rig.at;
    rig.tick(poseAt(rig.at + kPeriod, "map", 0.0, 0.0, 0.0, 0.01));
    rig.drive(150, 0.0, 2.0);   // 3 s at 2 m/s
    const double elapsed = static_cast<double>(rig.at - rig.start) * 1e-9;
    EXPECT_NEAR(rig.poses.back().pose.position.x, 2.0 * elapsed, 0.1);
    EXPECT_NEAR(rig.poses.back().pose.position.y, 0.0, 0.05);
    EXPECT_NEAR(yawOf(rig.poses.back().pose.orientation), 0.0, 0.02);
    EXPECT_NEAR(rig.twists.back().twist.linear.x, 2.0, 0.1);
    EXPECT_NEAR(rig.odoms.back().twist.twist.linear.x, 2.0, 0.1);
    // the measurements arrive and are used: the diagnostics are good
    EXPECT_EQ(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::OK);
}

TEST(EkfLocalizerStep, ThePoseIsPredictedFromTheTwistAloneWhenNoPoseArrives)
{
    Rig rig;
    rig.activate(true);
    rig.start = rig.at;
    rig.tick(poseAt(rig.at + kPeriod, "map", 0.0, 0.0, 0.0, 0.01));
    rig.drive(100, 0.0, 1.5, /*with_pose=*/false);   // 2 s of the twist alone
    const double elapsed = static_cast<double>(rig.at - rig.start) * 1e-9;
    EXPECT_NEAR(rig.poses.back().pose.position.x, 1.5 * elapsed, 0.1);
    // the pose gets less certain without a measurement of it
    EXPECT_GT(rig.pose_covs.back().pose.covariance[0], rig.pose_covs[1].pose.covariance[0]);
}

TEST(EkfLocalizerStep, APoseFarFromTheEstimateIsGatedOutAndTheDiagnosticsWarn)
{
    Rig rig;
    rig.activate(true);
    rig.start = rig.at;
    rig.tick(poseAt(rig.at + kPeriod, "map", 0.0, 0.0, 0.0, 0.01));
    rig.drive(50, 0.0, 0.0);   // standing, with measurements: a tight estimate
    ASSERT_EQ(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::OK);

    // 100 m away: beyond the Mahalanobis gate (pose_gate_dist 49.5)
    rig.tick(std::nullopt, poseAt(rig.at + kPeriod, "map", 100.0, 0.0, 0.0));
    EXPECT_LT(rig.poses.back().pose.position.x, 1.0);
    EXPECT_GE(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::WARN);
    // the gate is in the values of the main status
    const auto& values = rig.diagnostics.back().status.front().values;
    bool        found = false;
    for (const auto& kv : values) {
        found = found || kv.key.find("pose") != std::string::npos;
    }
    EXPECT_TRUE(found);
}

TEST(EkfLocalizerStep, WithoutMeasurementsTheDiagnosticsSayWhichIsNotUpdatedAtTheThresholds)
{
    Rig rig;
    rig.activate(true);
    rig.tick(poseAt(rig.at + kPeriod, "map", 0.0, 0.0, 0.0, 0.01));
    const auto message = [&] { return rig.diagnostics.back().status.front().message; };
    rig.drive(30, 0.0, 0.0, false, false);
    EXPECT_EQ(message().find("is not updated"), std::string::npos) << message();   // under 50 periods without an update
    rig.drive(40, 0.0, 0.0, false, false);                                         // 70: warn at 50
    EXPECT_NE(message().find("[WARN]pose is not updated"), std::string::npos) << message();
    EXPECT_NE(message().find("[WARN]twist is not updated"), std::string::npos) << message();
    rig.drive(50, 0.0, 0.0, false, false);                                         // 120: error at 100
    EXPECT_NE(message().find("[ERROR]pose is not updated"), std::string::npos) << message();
    EXPECT_NE(message().find("[ERROR]twist is not updated"), std::string::npos) << message();
    EXPECT_EQ(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::ERROR);
    // the time of the transition is in the status
    bool transition = false;
    for (const auto& kv : rig.diagnostics.back().status.front().values) {
        transition = transition || kv.key == "last_level_transition_timestamp";
    }
    EXPECT_TRUE(transition);
}

TEST(EkfLocalizerStep, TheDiagnosticsLeaveEveryPeriodOfTheirFrequencyAndAtOnceWhenTheyGetWorse)
{
    Rig rig;
    rig.activate(true);
    const size_t before = rig.diagnostics.size();
    rig.tick(poseAt(rig.at + kPeriod, "map", 0.0, 0.0, 0.0, 0.01));
    rig.start = rig.at;
    rig.drive(100, 0.0, 0.0);   // 2 s: 10 Hz is about 20 messages, not 100
    const size_t sent = rig.diagnostics.size() - before;
    EXPECT_GE(sent, 15U);
    EXPECT_LE(sent, 25U);
    // each has the three statuses of upstream: the merged one and the times of the two callbacks
    ASSERT_EQ(rig.diagnostics.back().status.size(), 3U);
    EXPECT_EQ(rig.diagnostics.back().status[1].name, "localization: ekf_localizer: callback_pose");
    EXPECT_EQ(rig.diagnostics.back().status[2].name, "localization: ekf_localizer: callback_twist");
    EXPECT_EQ(rig.diagnostics.back().status[1].values.front().key, "topic_time_stamp");
}

TEST(EkfLocalizerStep, TheServiceDeactivatesTheFilterAndTheEstimateStops)
{
    Rig rig;
    rig.activate(true);
    rig.tick(poseAt(rig.at + kPeriod, "map", 0.0, 0.0, 0.0, 0.01));
    rig.tick();
    const size_t before = rig.poses.size();
    EXPECT_GE(before, 2U);
    rig.activate(false);
    rig.tick();
    rig.tick();
    EXPECT_EQ(rig.poses.size(), before);
    EXPECT_EQ(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::WARN);

    // activated again, it needs a new initial pose: the one it had is gone
    rig.activate(true);
    rig.tick();
    EXPECT_EQ(rig.poses.size(), before);
    EXPECT_EQ(rig.mainLevel(), diagnostic_msgs::DiagnosticStatus::ERROR);
    rig.tick(poseAt(rig.at + kPeriod, "map", 9.0, 0.0, 0.0, 0.01));
    EXPECT_NEAR(rig.poses.back().pose.position.x, 9.0, 1e-9);
}

TEST(EkfLocalizerStep, AValueOutOfRangeStopsTheNodeFromStarting)
{
    {
        hypha::ConfigContext configuration(configWith("badrate", {{"predict_frequency", "0.0"}}));
        EXPECT_THROW(EkfLocalizerNode node, hypha::ConfigError);
    }
    {
        hypha::ConfigContext configuration(configWith("baddiagnostics", {{"diagnostics_publish_frequency", "0.0"}}));
        EXPECT_THROW(EkfLocalizerNode node, hypha::ConfigError);
    }
    {
        hypha::ConfigContext configuration(configWith("badframe", {{"pose_frame_id", "\"\""}}));
        EXPECT_THROW(EkfLocalizerNode node, hypha::ConfigError);
    }
}
