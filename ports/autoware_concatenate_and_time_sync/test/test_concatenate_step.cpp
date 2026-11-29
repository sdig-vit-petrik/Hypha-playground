// The step without a bus: hypha::testing::StepHarness runs ConcatenateAndTimeSyncNode::step() on the clouds, the twist and the
// transforms the test delivers. The parameter files are this test's (concatenate_test.toml and the two that include it).

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_concatenate_and_time_sync/concatenate_and_time_sync_node.h"
#include "concatenate_fixtures.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace {

using autoware_concatenate_and_time_sync::ConcatenateAndTimeSyncNode;
using hypha::Time;
using concatenate_fixtures::makeCloud;
using concatenate_fixtures::pointsOf;
using concatenate_fixtures::Points;
using concatenate_fixtures::stamp;
using PointCloud2 = ConcatenateAndTimeSyncNode::PointCloud2;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

geometry_msgs::TransformStamped translation(const std::string& parent, const std::string& child, double x, double y, double z)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.translation.z = z;
    transform.transform.rotation.w = 1.0;
    return transform;
}

geometry_msgs::TwistWithCovarianceStamped twist(double seconds, double linear_x)
{
    geometry_msgs::TwistWithCovarianceStamped message;
    message.header.stamp = stamp(seconds);
    message.header.frame_id = "base_link";
    message.twist.twist.linear.x = linear_x;
    return message;
}

// What the node sent, over all the steps of a test (the harness holds the last step's).
struct Rig
{
    explicit Rig(const char* config) : configuration(config), node(), harness(node) {}

    ConcatenateAndTimeSyncNode::CloudInput& input(const std::string& name)
    {
        for (auto& input : node.inputs()) {
            if (input.name == name) {
                return input;
            }
        }
        throw std::invalid_argument("no input " + name);
    }

    // the cloud of the input `name` arrives at `at` (ms after kStart), and the node steps 1 ms later
    void arrive(const std::string& name, const PointCloud2& cloud, int64_t at_ms)
    {
        const int64_t at = kStart + at_ms * kMilli;
        harness.deliver(input(name).port, std::vector<PointCloud2>{cloud}, Time::fromNanos(at));
        step(at_ms + 1);
    }

    // a step at `at_ms` after kStart, with what was delivered
    void step(int64_t at_ms)
    {
        harness.step(node, stepAt(kStart + at_ms * kMilli));
        for (auto& cloud : harness.sent(node.output)) {
            output.push_back(std::move(cloud));
        }
        for (auto& info : harness.sent(node.output_info)) {
            infos.push_back(std::move(info));
        }
        for (auto& status : harness.sent(node.diagnostics)) {
            statuses.push_back(std::move(status));
        }
        for (auto& input : node.inputs()) {
            if (input.synchronized) {
                for (auto& cloud : harness.sent(*input.synchronized)) {
                    synchronized[input.name].push_back(std::move(cloud));
                }
            }
        }
    }

    const diagnostic_msgs::DiagnosticStatus& lastStatus() const
    {
        return statuses.back().status.front();
    }

    hypha::ConfigContext                                           configuration;
    ConcatenateAndTimeSyncNode                                     node;
    hypha::testing::StepHarness                                    harness;
    std::vector<PointCloud2>                                       output;
    std::vector<autoware_sensing_msgs::ConcatenatedPointCloudInfo> infos;
    std::vector<diagnostic_msgs::DiagnosticArray>                  statuses;
    std::map<std::string, std::vector<PointCloud2>>                synchronized;
};

}  // namespace

TEST(ConcatenateStep, AGroupWithACloudOfEveryInputIsSentAsOneCloud)
{
    Rig rig(CONCATENATE_TEST_CONFIG);
    rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.02), 0);
    EXPECT_TRUE(rig.output.empty()) << "the group waits for the other two";
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}, {2.5F, 0.0F, 0.0F}}, "base_link", 20.0), 20);
    EXPECT_TRUE(rig.output.empty());
    rig.arrive("left", makeCloud({{3.0F, 0.0F, 0.0F}}, "base_link", 20.01), 40);

    ASSERT_EQ(rig.output.size(), 1U);
    const PointCloud2& cloud = rig.output[0];
    EXPECT_EQ(cloud.header.frame_id, "base_link");
    // the stamp of the oldest cloud of the group
    EXPECT_EQ(cloud.header.stamp.secs, 20U);
    EXPECT_EQ(cloud.header.stamp.nsecs, 0U);
    EXPECT_EQ(cloud.width, 4U);
    EXPECT_EQ(cloud.height, 1U);
    EXPECT_EQ(cloud.point_step, 16U);
    // the order of a group is the order of its map; the points are the clouds' own
    auto points = pointsOf(cloud);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (Points{{1.0F, 0.0F, 0.0F}, {2.0F, 0.0F, 0.0F}, {2.5F, 0.0F, 0.0F}, {3.0F, 0.0F, 0.0F}}));

    ASSERT_EQ(rig.infos.size(), 1U);
    EXPECT_EQ(rig.infos[0].source_info.size(), 3U);
    for (const auto& source : rig.infos[0].source_info) {
        EXPECT_EQ(source.status, autoware_sensing_msgs::SourcePointCloudInfo::STATUS_OK) << source.topic;
    }
    ASSERT_FALSE(rig.statuses.empty());
    EXPECT_EQ(rig.lastStatus().level, diagnostic_msgs::DiagnosticStatus::OK);

    // each input's compensated cloud, with the stamp of the oldest
    for (const char* name : {"right", "top", "left"}) {
        ASSERT_EQ(rig.synchronized[name].size(), 1U) << name;
        EXPECT_EQ(rig.synchronized[name][0].header.stamp.nsecs, 0U) << name;
    }
    EXPECT_EQ(pointsOf(rig.synchronized["top"][0]), (Points{{2.0F, 0.0F, 0.0F}, {2.5F, 0.0F, 0.0F}}));
}

TEST(ConcatenateStep, AGroupThatWaitedTheTimeoutIsSentWithTheCloudsItHas)
{
    Rig rig(CONCATENATE_TEST_CONFIG);
    rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.0), 0);
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 20.0), 20);

    rig.step(150);
    EXPECT_TRUE(rig.output.empty()) << "timeout_sec is 0.2 s from the first cloud";
    // the fallback step of the triggers: no cloud, 200 ms after the first one
    rig.step(205);
    ASSERT_EQ(rig.output.size(), 1U);
    EXPECT_EQ(rig.output[0].width, 2U);

    ASSERT_EQ(rig.infos.size(), 1U);
    int ok = 0;
    for (const auto& source : rig.infos[0].source_info) {
        ok += source.status == autoware_sensing_msgs::SourcePointCloudInfo::STATUS_OK;
        if (source.topic == "left") {
            EXPECT_EQ(source.status, autoware_sensing_msgs::SourcePointCloudInfo::STATUS_TIMEOUT);
        }
    }
    EXPECT_EQ(ok, 2);

    // the group is sent once: later steps send nothing
    rig.step(300);
    EXPECT_EQ(rig.output.size(), 1U);
}

TEST(ConcatenateStep, ACloudInAnotherFrameIsMovedIntoTheOutputFrameAndWithoutTheTransformItIsDropped)
{
    Rig rig(CONCATENATE_TEST_CONFIG);
    // no transform of the frame of `left` yet: its cloud is left out and said to be invalid
    rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.0), 0);
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 20.0), 10);
    rig.arrive("left", makeCloud({{0.0F, 0.0F, 0.0F}}, "left_lidar", 20.0), 20);
    ASSERT_EQ(rig.output.size(), 1U);
    EXPECT_EQ(rig.output[0].width, 2U);
    ASSERT_EQ(rig.infos.size(), 1U);
    for (const auto& source : rig.infos[0].source_info) {
        if (source.topic == "left") {
            EXPECT_EQ(source.status, autoware_sensing_msgs::SourcePointCloudInfo::STATUS_INVALID);
        }
    }
    EXPECT_EQ(rig.lastStatus().level, diagnostic_msgs::DiagnosticStatus::ERROR);

    // the lidar is at (5, 0, 0) of base_link
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {translation("base_link", "left_lidar", 5.0, 0.0, 0.0)});
    rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.1), 100);
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 20.1), 110);
    rig.arrive("left", makeCloud({{0.5F, 0.0F, 0.0F}}, "left_lidar", 20.1), 120);
    ASSERT_EQ(rig.output.size(), 2U);
    auto points = pointsOf(rig.output[1]);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (Points{{1.0F, 0.0F, 0.0F}, {2.0F, 0.0F, 0.0F}, {5.5F, 0.0F, 0.0F}}));
    EXPECT_EQ(rig.lastStatus().level, diagnostic_msgs::DiagnosticStatus::OK);
    // the synchronized cloud of the lidar goes back into its own frame (keep_input_frame_in_synchronized_pointcloud)
    // (the first group sent none: a dropped cloud has no synchronized one)
    ASSERT_EQ(rig.synchronized["left"].size(), 1U);
    EXPECT_EQ(rig.synchronized["left"][0].header.frame_id, "left_lidar");
    EXPECT_EQ(pointsOf(rig.synchronized["left"][0]), (Points{{0.5F, 0.0F, 0.0F}}));
}

TEST(ConcatenateStep, AGroupOlderThanTheLastOneIsNotSentExceptWhenTheBagLooped)
{
    Rig rig(CONCATENATE_TEST_CONFIG);
    const auto group = [&rig](double seconds, int64_t at_ms) {
        rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", seconds), at_ms);
        rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", seconds), at_ms + 5);
        rig.arrive("left", makeCloud({{3.0F, 0.0F, 0.0F}}, "base_link", seconds), at_ms + 10);
    };
    group(21.0, 0);
    ASSERT_EQ(rig.output.size(), 1U);

    // 0.5 s older than the cloud before: late, dropped; the info of it is sent
    group(20.5, 100);
    EXPECT_EQ(rig.output.size(), 1U);
    EXPECT_EQ(rig.infos.size(), 2U);
    EXPECT_EQ(rig.lastStatus().level, diagnostic_msgs::DiagnosticStatus::ERROR);

    // more than rosbag_length (10 s) older: the bag started again, sent
    group(5.0, 200);
    EXPECT_EQ(rig.output.size(), 2U);
}

TEST(ConcatenateStep, ACloudThatIsNotInTheLayoutOfPointXyzircIsRefused)
{
    Rig rig(CONCATENATE_TEST_CONFIG);
    PointCloud2 cloud = makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.0);
    cloud.fields.resize(4);  // x, y, z, intensity
    rig.arrive("right", cloud, 0);
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 20.0), 5);
    rig.arrive("left", makeCloud({{3.0F, 0.0F, 0.0F}}, "base_link", 20.0), 10);
    EXPECT_TRUE(rig.output.empty()) << "right is missing: the group waits";
    rig.step(250);
    ASSERT_EQ(rig.output.size(), 1U);
    EXPECT_EQ(rig.output[0].width, 2U);
}

TEST(ConcatenateStep, TheCloudsOfTheAdvancedMatchingJoinTheGroupOfTheirStamps)
{
    Rig rig(CONCATENATE_ADVANCED_CONFIG);
    // the lidars are 40 ms apart: right 0, top +40 ms, left +80 ms; two scans, the second 100 ms after the first, delivered so
    // that by arrival alone the top and the left of the first scan would join the second
    rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.000), 0);
    rig.arrive("right", makeCloud({{4.0F, 0.0F, 0.0F}}, "base_link", 20.100), 5);
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 20.040), 10);
    rig.arrive("left", makeCloud({{3.0F, 0.0F, 0.0F}}, "base_link", 20.080), 15);
    ASSERT_EQ(rig.output.size(), 1U);
    auto points = pointsOf(rig.output[0]);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (Points{{1.0F, 0.0F, 0.0F}, {2.0F, 0.0F, 0.0F}, {3.0F, 0.0F, 0.0F}}));

    rig.arrive("top", makeCloud({{5.0F, 0.0F, 0.0F}}, "base_link", 20.140), 20);
    rig.arrive("left", makeCloud({{6.0F, 0.0F, 0.0F}}, "base_link", 20.180), 25);
    ASSERT_EQ(rig.output.size(), 2U);
    points = pointsOf(rig.output[1]);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (Points{{4.0F, 0.0F, 0.0F}, {5.0F, 0.0F, 0.0F}, {6.0F, 0.0F, 0.0F}}));
    // the info of the advanced strategy carries its reference window
    EXPECT_EQ(rig.infos[1].matching_strategy, autoware_sensing_msgs::ConcatenatedPointCloudInfo::STRATEGY_ADVANCED);
    EXPECT_FALSE(rig.infos[1].matching_strategy_config.empty());
}

TEST(ConcatenateStep, ACloudIsBroughtBackToTheStampOfTheOldestWithTheMotionOfTheVehicle)
{
    Rig rig(CONCATENATE_MOTION_CONFIG);
    EXPECT_TRUE(rig.node.twist().has_value());
    // the vehicle goes 10 m/s forward: 30 twists, 10 ms apart, around the stamps of the clouds, all in one delivery
    std::vector<geometry_msgs::TwistWithCovarianceStamped> twists;
    for (int i = 0; i <= 30; ++i) {
        twists.push_back(twist(19.95 + 0.01 * i, 10.0));
    }
    rig.harness.deliver(*rig.node.twist(), twists, Time::fromNanos(kStart - kMilli));
    // the first cloud is 0.1 s older than the other two: those two are seen from where the vehicle was at its stamp, 1 m behind
    rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.0), 0);
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 20.1), 10);
    rig.arrive("left", makeCloud({{3.0F, 0.0F, 0.0F}}, "base_link", 20.1), 20);
    ASSERT_EQ(rig.output.size(), 1U);
    auto points = pointsOf(rig.output[0]);
    std::sort(points.begin(), points.end());
    ASSERT_EQ(points.size(), 3U);
    EXPECT_NEAR(points[0][0], 1.0F, 1e-4);
    EXPECT_NEAR(points[1][0], 3.0F, 1e-3);
    EXPECT_NEAR(points[2][0], 4.0F, 1e-3);
}

TEST(ConcatenateStep, WithoutATwistTheCloudsAreNotMoved)
{
    Rig rig(CONCATENATE_MOTION_CONFIG);
    rig.arrive("right", makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 20.0), 0);
    rig.arrive("top", makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 20.1), 10);
    rig.arrive("left", makeCloud({{3.0F, 0.0F, 0.0F}}, "base_link", 20.1), 20);
    ASSERT_EQ(rig.output.size(), 1U);
    auto points = pointsOf(rig.output[0]);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (Points{{1.0F, 0.0F, 0.0F}, {2.0F, 0.0F, 0.0F}, {3.0F, 0.0F, 0.0F}}));
}
