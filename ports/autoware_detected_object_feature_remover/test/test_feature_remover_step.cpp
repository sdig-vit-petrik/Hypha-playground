// The step without a bus: hypha::testing::StepHarness runs DetectedObjectFeatureRemoverNode::step() on the objects the test delivers,
// with the shipped parameter file config/autoware_detected_object_feature_remover.toml (and a copy of it that turns the convex hull on).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware_detected_object_feature_remover/feature_remover_node.h"

#include <autoware_pcl_conversions/hypha_pcl_conversions.hpp>

#include <gtest/gtest.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using autoware_detected_object_feature_remover::DetectedObjectFeatureRemoverNode;
using hypha::Time;
using Label = autoware_perception_msgs::ObjectClassification;
using Objects = autoware_perception_msgs::DetectedObjects;
using ObjectsWithFeature = tier4_perception_msgs::DetectedObjectsWithFeature;
using Shape = autoware_perception_msgs::Shape;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

/// The shipped parameter file, or a copy of it with the convex hull conversion turned on.
std::string parameterFile(bool convex_hull)
{
    if (!convex_hull) {
        return FEATURE_REMOVER_TEST_CONFIG;
    }
    std::ifstream      in(FEATURE_REMOVER_TEST_CONFIG);
    std::ostringstream text;
    text << in.rdbuf();
    std::string       parameters = text.str();
    const std::string off = "run_convex_hull_conversion = false";
    parameters.replace(parameters.find(off), off.size(), "run_convex_hull_conversion = true");
    const auto path = std::filesystem::temp_directory_path() / "feature_remover_hull.toml";
    std::ofstream(path) << parameters;
    return path.string();
}

/// A box of points, `length` x `width` x `height`, its corner at (x, y, z), a point on a 5 cm grid on each side.
sensor_msgs::PointCloud2 box(double x, double y, double z, double length, double width, double height)
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    for (double i = 0.0; i <= length + 1e-9; i += 0.05) {
        for (double j = 0.0; j <= width + 1e-9; j += 0.05) {
            cloud.push_back(pcl::PointXYZ(static_cast<float>(x + i), static_cast<float>(y + j), static_cast<float>(z)));
            cloud.push_back(pcl::PointXYZ(static_cast<float>(x + i), static_cast<float>(y + j), static_cast<float>(z + height)));
        }
    }
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = "base_link";
    return message;
}

tier4_perception_msgs::DetectedObjectWithFeature objectAt(double x, double y, const sensor_msgs::PointCloud2& cluster)
{
    tier4_perception_msgs::DetectedObjectWithFeature object;
    autoware_perception_msgs::ObjectClassification classification;
    classification.label = Label::UNKNOWN;
    classification.probability = 1.0F;
    object.object.classification.push_back(classification);
    object.object.kinematics.pose_with_covariance.pose.position.x = x;
    object.object.kinematics.pose_with_covariance.pose.position.y = y;
    object.object.kinematics.pose_with_covariance.pose.orientation.w = 1.0;
    object.object.shape.type = Shape::BOUNDING_BOX;
    object.object.shape.dimensions.x = 4.0;
    object.feature.cluster = cluster;
    return object;
}

struct Rig
{
    explicit Rig(bool convex_hull = false) : configuration(parameterFile(convex_hull)), node(), harness(node) {}

    std::vector<Objects> send(std::vector<ObjectsWithFeature> messages)
    {
        harness.deliver(node.input, std::move(messages), Time::fromNanos(at));
        harness.step(node, stepAt(at + 10 * kMilli));
        at += 100 * kMilli;
        return harness.sent(node.output);
    }

    int64_t                          at = kStart;
    hypha::ConfigContext             configuration;
    DetectedObjectFeatureRemoverNode node;
    hypha::testing::StepHarness      harness;
};

}  // namespace

TEST(FeatureRemoverStep, TheObjectsAreSentAsTheyAreWithoutTheirClusters)
{
    Rig                rig;
    ObjectsWithFeature input;
    input.header.frame_id = "base_link";
    input.header.stamp.secs = 20;
    input.feature_objects.push_back(objectAt(10.0, 3.0, box(9.0, 2.5, 0.0, 2.0, 1.0, 1.0)));
    input.feature_objects.push_back(objectAt(-4.0, 1.0, box(-5.0, 0.5, 0.0, 2.0, 1.0, 1.0)));
    const auto sent = rig.send({input});
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].header.frame_id, "base_link");
    EXPECT_EQ(sent[0].header.stamp.secs, 20U);
    ASSERT_EQ(sent[0].objects.size(), 2U);
    EXPECT_EQ(sent[0].objects[0], input.feature_objects[0].object);
    EXPECT_EQ(sent[0].objects[1], input.feature_objects[1].object);
}

TEST(FeatureRemoverStep, AMessageWithoutObjectsIsSentEmpty)
{
    Rig                rig;
    ObjectsWithFeature input;
    input.header.frame_id = "base_link";
    const auto sent = rig.send({input});
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].header.frame_id, "base_link");
    EXPECT_TRUE(sent[0].objects.empty());
}

TEST(FeatureRemoverStep, EachMessageOfAStepIsSentInTheOrderItCame)
{
    Rig                             rig;
    std::vector<ObjectsWithFeature> inputs(3);
    for (size_t i = 0; i < inputs.size(); ++i) {
        inputs[i].header.stamp.secs = 20 + static_cast<uint32_t>(i);
        inputs[i].feature_objects.push_back(objectAt(static_cast<double>(i), 0.0, sensor_msgs::PointCloud2{}));
    }
    const auto sent = rig.send(inputs);
    ASSERT_EQ(sent.size(), 3U);
    for (size_t i = 0; i < sent.size(); ++i) {
        EXPECT_EQ(sent[i].header.stamp.secs, 20U + i);
        ASSERT_EQ(sent[i].objects.size(), 1U);
        EXPECT_DOUBLE_EQ(sent[i].objects[0].kinematics.pose_with_covariance.pose.position.x, static_cast<double>(i));
    }
}

TEST(FeatureRemoverStep, TheConvexHullConversionMakesTheShapeThePolygonOfTheCluster)
{
    Rig                rig(true);
    ObjectsWithFeature input;
    input.feature_objects.push_back(objectAt(0.0, 0.0, box(9.0, 2.5, 0.5, 2.0, 1.0, 1.5)));
    const auto sent = rig.send({input});
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent[0].objects.size(), 1U);
    const auto& object = sent[0].objects[0];
    EXPECT_EQ(object.shape.type, Shape::POLYGON);
    // the four corners of the rectangle, about its centroid
    EXPECT_EQ(object.shape.footprint.points.size(), 4U);
    for (const auto& point : object.shape.footprint.points) {
        EXPECT_NEAR(std::abs(point.x), 1.0, 1e-3);
        EXPECT_NEAR(std::abs(point.y), 0.5, 1e-3);
        EXPECT_FLOAT_EQ(point.z, 0.0F);
    }
    EXPECT_NEAR(object.shape.dimensions.z, 1.5, 1e-4);
    const auto& position = object.kinematics.pose_with_covariance.pose.position;
    EXPECT_NEAR(position.x, 10.0, 1e-3);
    EXPECT_NEAR(position.y, 3.0, 1e-3);
    EXPECT_NEAR(position.z, 0.5 + 0.75, 1e-4);
    // the label is the input's
    EXPECT_EQ(object.classification[0].label, Label::UNKNOWN);
}
