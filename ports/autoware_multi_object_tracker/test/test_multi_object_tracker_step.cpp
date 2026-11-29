// The step without a bus: hypha::testing::StepHarness runs MultiObjectTrackerNode::step() on the detections, the odometry and the
// transforms the test delivers. The parameter file is the shipped config/autoware_multi_object_tracker.toml, a copy of it with a value
// changed for the cases that need it. A detection of a car moves at constant speed; the tracker has to follow it, with the id it gave.

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_multi_object_tracker/multi_object_tracker_node.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

using autoware_multi_object_tracker::MultiObjectTrackerNode;
using hypha::Time;
using Detections = autoware_perception_msgs::DetectedObjects;
using Label = autoware_perception_msgs::ObjectClassification;
using Shape = autoware_perception_msgs::Shape;
using Tracks = autoware_perception_msgs::TrackedObjects;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;
constexpr int64_t kPeriod = 100 * kMilli;  // the detections come at 10 Hz
constexpr int64_t kLatency = 50 * kMilli;  // from the stamp of a detection to the step that takes it in

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

// The shipped parameter file with the values of `replacements` ("key = " lines) set, written to the build directory.
std::string configWith(const std::string& name, const std::map<std::string, std::string>& replacements, const std::string& added = "")
{
    std::ifstream shipped(TRACKER_TEST_CONFIG);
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
    content += "\n" + added;
    const std::filesystem::path path = std::filesystem::path(TRACKER_TEST_DIR) / (name + ".toml");
    std::ofstream(path) << content;
    return path.string();
}

autoware_perception_msgs::DetectedObject carAt(double x, double y, double yaw = 0.0)
{
    autoware_perception_msgs::DetectedObject object;
    autoware_perception_msgs::ObjectClassification classification;
    classification.label = Label::CAR;
    classification.probability = 1.0F;
    object.classification.push_back(classification);
    object.existence_probability = 1.0F;
    auto& pose = object.kinematics.pose_with_covariance.pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.orientation.z = std::sin(yaw / 2.0);
    pose.orientation.w = std::cos(yaw / 2.0);
    object.kinematics.orientation_availability = autoware_perception_msgs::DetectedObjectKinematics::AVAILABLE;
    object.shape.type = Shape::BOUNDING_BOX;
    object.shape.dimensions.x = 4.5;
    object.shape.dimensions.y = 1.8;
    object.shape.dimensions.z = 1.6;
    return object;
}

Detections detectionsAt(int64_t stamp, const std::string& frame, std::vector<autoware_perception_msgs::DetectedObject> objects)
{
    Detections message;
    message.header.stamp = hypha::toRosTime(Time::fromNanos(stamp));
    message.header.frame_id = frame;
    message.objects = std::move(objects);
    return message;
}

geometry_msgs::TransformStamped transformOf(const std::string& parent, const std::string& child, double x, double y)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.rotation.w = 1.0;
    return transform;
}

std::array<uint8_t, 16> idOf(const autoware_perception_msgs::TrackedObject& track)
{
    return track.object_id.uuid;
}

struct Rig
{
    explicit Rig(const std::string& config = TRACKER_TEST_CONFIG) : configuration(config), node(), harness(node)
    {
        // the vehicle stands at the origin of the world
        hypha::testing::deliverStatic(harness, node.transforms, {transformOf("map", "base_link", 0.0, 0.0)});
    }

    // One detection period: the detections of the stamp are delivered, the step runs, what it sent is kept.
    void tick(std::vector<autoware_perception_msgs::DetectedObject> objects, const std::string& frame = "map")
    {
        harness.deliver(node.detectionPort(0), std::vector<Detections>{detectionsAt(at, frame, std::move(objects))}, Time::fromNanos(at + kLatency));
        harness.step(node, stepAt(at + kLatency));
        for (const auto& message : harness.sent(node.objects)) {
            tracks.push_back(message);
        }
        at += kPeriod;
    }

    int64_t                     at = kStart;
    hypha::ConfigContext        configuration;
    MultiObjectTrackerNode      node;
    hypha::testing::StepHarness harness;
    std::vector<Tracks>         tracks;
};

}  // namespace

TEST(MultiObjectTrackerStep, ACarThatKeepsMovingIsOneTrackWithItsVelocity)
{
    Rig rig;
    for (int i = 0; i < 30; ++i) {
        // 10 m/s along x
        rig.tick({carAt(5.0 + 10.0 * 0.1 * i, 3.0)});
    }
    ASSERT_FALSE(rig.tracks.empty());
    const Tracks& last = rig.tracks.back();
    EXPECT_EQ(last.header.frame_id, "map");
    ASSERT_EQ(last.objects.size(), 1U);
    const auto& track = last.objects[0];
    const auto& position = track.kinematics.pose_with_covariance.pose.position;
    const auto& velocity = track.kinematics.twist_with_covariance.twist.linear;
    EXPECT_NEAR(position.x, 5.0 + 10.0 * 0.1 * 29, 1.5);
    EXPECT_NEAR(position.y, 3.0, 0.3);
    EXPECT_NEAR(velocity.x, 10.0, 1.0);
    EXPECT_NEAR(velocity.y, 0.0, 0.5);
    EXPECT_EQ(track.classification.at(0).label, Label::CAR);
}

TEST(MultiObjectTrackerStep, TheIdOfATrackStaysAndTwoObjectsHaveTwo)
{
    Rig rig;
    for (int i = 0; i < 30; ++i) {
        rig.tick({carAt(20.0 + 0.5 * i, 3.0), carAt(40.0, -10.0 + 0.5 * i)});
    }
    std::set<std::array<uint8_t, 16>> ids;
    for (const Tracks& message : rig.tracks) {
        for (const auto& track : message.objects) {
            ids.insert(idOf(track));
        }
    }
    EXPECT_EQ(ids.size(), 2U);
    EXPECT_EQ(rig.tracks.back().objects.size(), 2U);
}

TEST(MultiObjectTrackerStep, TheTrackOfAnObjectThatIsNoMoreDetectedIsDropped)
{
    Rig rig;
    for (int i = 0; i < 20; ++i) {
        rig.tick({carAt(20.0, 3.0)});
    }
    ASSERT_EQ(rig.tracks.back().objects.size(), 1U);
    // 5 s without a detection of it (the detections go on, of nothing)
    for (int i = 0; i < 50; ++i) {
        rig.tick({});
    }
    EXPECT_TRUE(rig.tracks.back().objects.empty());
}

TEST(MultiObjectTrackerStep, ADetectionOfAnotherFrameIsBroughtIntoTheWorld)
{
    Rig rig;
    // the vehicle is at (100, 50): a car 20 m ahead of it is at (120, 50) in the world
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {transformOf("map", "base_link", 100.0, 50.0)});
    for (int i = 0; i < 20; ++i) {
        rig.tick({carAt(20.0, 0.0)}, "base_link");
    }
    ASSERT_EQ(rig.tracks.back().objects.size(), 1U);
    const auto& position = rig.tracks.back().objects[0].kinematics.pose_with_covariance.pose.position;
    EXPECT_NEAR(position.x, 120.0, 0.5);
    EXPECT_NEAR(position.y, 50.0, 0.5);
}

TEST(MultiObjectTrackerStep, WithTheOdometryAsTheEgoSourceTheDetectionsAreBroughtIntoTheWorldByIt)
{
    Rig rig(configWith("tracker_odometry", {{"ego_source", "\"odometry\""}}, "[ports.inputs.odometry]\ntopic = \"~/input/odometry\"\nsilence_ms = 1000\n"));
    for (int i = 0; i < 20; ++i) {
        // the vehicle is at (200, 10), still; the odometry of the stamp of the detection and of the step
        nav_msgs::Odometry odometry;
        odometry.header.frame_id = "map";
        odometry.child_frame_id = "base_link";
        odometry.pose.pose.position.x = 200.0;
        odometry.pose.pose.position.y = 10.0;
        odometry.pose.pose.orientation.w = 1.0;
        odometry.header.stamp = hypha::toRosTime(Time::fromNanos(rig.at));
        rig.harness.deliver(rig.node.odometry, std::vector<nav_msgs::Odometry>{odometry}, Time::fromNanos(rig.at + kLatency / 2));
        rig.tick({carAt(20.0, 0.0)}, "base_link");
    }
    ASSERT_EQ(rig.tracks.back().objects.size(), 1U);
    const auto& position = rig.tracks.back().objects[0].kinematics.pose_with_covariance.pose.position;
    EXPECT_NEAR(position.x, 220.0, 0.5);
    EXPECT_NEAR(position.y, 10.0, 0.5);
}

TEST(MultiObjectTrackerStep, WithPublishOnTimerTheTracksAreSentAtThePublishRateWithoutDetections)
{
    // the cycle is the timer: 10 times the publish rate (10 Hz), so a step each 10 ms
    Rig rig(configWith("tracker_timer", {{"publish_on_timer", "true"}}));
    int64_t now = kStart;
    auto    step = [&](std::vector<Detections> detections) {
        if (!detections.empty()) {
            rig.harness.deliver(rig.node.detectionPort(0), std::move(detections), Time::fromNanos(now));
        }
        rig.harness.step(rig.node, stepAt(now));
        for (const auto& message : rig.harness.sent(rig.node.objects)) {
            rig.tracks.push_back(message);
        }
        now += 10 * kMilli;
    };
    // a car standing 2 s, detected each 100 ms
    for (int i = 0; i < 20; ++i) {
        std::vector<Detections> detections;
        detections.push_back(detectionsAt(now - 20 * kMilli, "map", {carAt(15.0, 3.0)}));
        step(std::move(detections));
        for (int j = 0; j < 9; ++j) {
            step({});
        }
    }
    const size_t with_detections = rig.tracks.size();
    EXPECT_GE(with_detections, 15U);
    EXPECT_LE(with_detections, 25U);   // about 10 a second, for 2 s
    // the detections stop: the track is published on, and extrapolated, for the time that it lives
    for (int j = 0; j < 50; ++j) {
        step({});
    }
    EXPECT_GE(rig.tracks.size() - with_detections, 3U);
    EXPECT_LE(rig.tracks.size() - with_detections, 7U);
}

TEST(MultiObjectTrackerStep, TheTwistOfATrackIsInTheFrameOfTheObject)
{
    Rig rig;
    const double yaw = M_PI / 2.0;   // the car heads along y of the world, and goes that way at 10 m/s
    for (int i = 0; i < 30; ++i) {
        rig.tick({carAt(3.0, 5.0 + 10.0 * 0.1 * i, yaw)});
    }
    ASSERT_EQ(rig.tracks.back().objects.size(), 1U);
    const auto& twist = rig.tracks.back().objects[0].kinematics.twist_with_covariance.twist.linear;
    EXPECT_NEAR(twist.x, 10.0, 1.0);   // along the object, which is along y of the world
    EXPECT_NEAR(twist.y, 0.0, 0.5);
}
