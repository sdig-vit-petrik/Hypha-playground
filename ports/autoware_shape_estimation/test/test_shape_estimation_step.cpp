// The step without a bus: hypha::testing::StepHarness runs ShapeEstimationNode::step() on the clusters the test delivers, with the
// shipped parameter file config/autoware_shape_estimation.toml.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware_shape_estimation/shape_estimation_node.h"

#include <autoware_pcl_conversions/hypha_pcl_conversions.hpp>

#include <gtest/gtest.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdint>
#include <vector>

namespace {

using autoware_shape_estimation::ShapeEstimationNode;
using hypha::Time;
using Label = autoware_perception_msgs::ObjectClassification;
using Objects = tier4_perception_msgs::DetectedObjectsWithFeature;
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

/// The points of the sides of a rectangle `length` x `width` centred at (cx, cy), turned by `yaw`, as a lidar sees a car: two sides.
sensor_msgs::PointCloud2 rectangle(double cx, double cy, double length, double width, double yaw, double height)
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto    add = [&](double x, double y, double z) {
        cloud.push_back(pcl::PointXYZ(static_cast<float>(cx + c * x - s * y), static_cast<float>(cy + s * x + c * y), static_cast<float>(z)));
    };
    for (int i = 0; i <= 45; ++i) {
        for (int k = 0; k < 4; ++k) {
            const double z = height * k / 3.0;
            add(-length / 2 + length * i / 45.0, -width / 2, z);   // the long side that the lidar sees
            add(-length / 2, -width / 2 + width * i / 45.0, z);    // and the short side
        }
    }
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = "base_link";
    return message;
}

tier4_perception_msgs::DetectedObjectWithFeature clusterOf(uint8_t label, const sensor_msgs::PointCloud2& points)
{
    tier4_perception_msgs::DetectedObjectWithFeature object;
    autoware_perception_msgs::ObjectClassification classification;
    classification.label = label;
    classification.probability = 1.0F;
    object.object.classification.push_back(classification);
    object.feature.cluster = points;
    return object;
}

struct Rig
{
    Rig() : configuration(SHAPE_ESTIMATION_TEST_CONFIG), node(), harness(node) {}

    std::vector<Objects> send(const Objects& objects)
    {
        harness.deliver(node.input, std::vector<Objects>{objects}, Time::fromNanos(at));
        harness.step(node, stepAt(at + 10 * kMilli));
        at += 100 * kMilli;
        return harness.sent(node.objects);
    }

    int64_t                     at = kStart;
    hypha::ConfigContext        configuration;
    ShapeEstimationNode         node;
    hypha::testing::StepHarness harness;
};

}  // namespace

TEST(ShapeEstimationStep, ACarClusterIsABoundingBoxOfItsSizeAtItsPose)
{
    Rig     rig;
    Objects input;
    input.header.frame_id = "base_link";
    input.header.stamp.secs = 20;
    input.feature_objects.push_back(clusterOf(Label::CAR, rectangle(10.0, 3.0, 4.6, 1.9, 0.3, 1.5)));
    const auto sent = rig.send(input);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent[0].feature_objects.size(), 1U);
    EXPECT_EQ(sent[0].header.frame_id, "base_link");
    EXPECT_EQ(sent[0].header.stamp.secs, 20U);
    const auto& object = sent[0].feature_objects[0].object;
    EXPECT_EQ(object.shape.type, Shape::BOUNDING_BOX);
    // the corrector of a car makes the box a car's: of the size of the points, and no larger than a car is
    EXPECT_GT(object.shape.dimensions.x, 3.0);
    EXPECT_LT(object.shape.dimensions.x, 6.5);
    EXPECT_GT(object.shape.dimensions.y, 1.2);
    EXPECT_LT(object.shape.dimensions.y, 2.5);
    EXPECT_GT(object.shape.dimensions.z, 1.0);
    const auto& position = object.kinematics.pose_with_covariance.pose.position;
    EXPECT_NEAR(position.x, 10.0, 1.5);
    EXPECT_NEAR(position.y, 3.0, 1.5);
    // the cluster stays with the object, and the label
    EXPECT_FALSE(sent[0].feature_objects[0].feature.cluster.data.empty());
    EXPECT_EQ(object.classification[0].label, Label::CAR);
    // the yaw of the box is the one of the car, up to a half turn
    const auto& q = object.kinematics.pose_with_covariance.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    EXPECT_NEAR(std::remainder(yaw - 0.3, M_PI), 0.0, 0.2);
}

TEST(ShapeEstimationStep, APedestrianIsACylinderAndAnUnknownIsAPolygon)
{
    Rig     rig;
    Objects input;
    input.header.frame_id = "base_link";
    input.feature_objects.push_back(clusterOf(Label::PEDESTRIAN, rectangle(8.0, -2.0, 0.5, 0.5, 0.0, 1.7)));
    input.feature_objects.push_back(clusterOf(Label::UNKNOWN, rectangle(12.0, 5.0, 2.0, 1.0, 0.0, 1.0)));
    const auto sent = rig.send(input);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent[0].feature_objects.size(), 2U);
    EXPECT_EQ(sent[0].feature_objects[0].object.shape.type, Shape::CYLINDER);
    EXPECT_GT(sent[0].feature_objects[0].object.shape.dimensions.z, 1.0);
    EXPECT_EQ(sent[0].feature_objects[1].object.shape.type, Shape::POLYGON);
    EXPECT_GE(sent[0].feature_objects[1].object.shape.footprint.points.size(), 3U);
}

TEST(ShapeEstimationStep, AnEmptyClusterIsSkippedAndTheDiagnosticsCountWhatWasEstimated)
{
    Rig     rig;
    Objects input;
    input.feature_objects.push_back(clusterOf(Label::CAR, sensor_msgs::PointCloud2{}));
    input.feature_objects.push_back(clusterOf(Label::PEDESTRIAN, rectangle(8.0, -2.0, 0.5, 0.5, 0.0, 1.7)));
    const auto sent = rig.send(input);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].feature_objects.size(), 1U);
    EXPECT_EQ(rig.node.objectsEstimated(), 1U);

    std::vector<std::string> keys;
    for (int i = 1; i <= 15; ++i) {
        rig.harness.step(rig.node, stepAt(rig.at + i * 100 * kMilli));
        for (const auto& array : rig.harness.sent(rig.node.diagnostics)) {
            keys.clear();
            for (const auto& value : array.status.front().values) {
                keys.push_back(value.key + "=" + value.value);
            }
        }
    }
    ASSERT_EQ(keys.size(), 2U);
    EXPECT_EQ(keys[0], "objects_estimated=1");
}

TEST(ShapeEstimationStep, ABatchOfObjectsKeepsTheirOrderAndTheirNumber)
{
    Rig     rig;
    Objects input;
    for (int i = 0; i < 20; ++i) {
        input.feature_objects.push_back(clusterOf(Label::PEDESTRIAN, rectangle(5.0 + i, -2.0, 0.5, 0.5, 0.0, 1.7)));
    }
    const auto sent = rig.send(input);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent[0].feature_objects.size(), 20U);
    for (int i = 1; i < 20; ++i) {
        EXPECT_GT(sent[0].feature_objects[i].object.kinematics.pose_with_covariance.pose.position.x,
                  sent[0].feature_objects[i - 1].object.kinematics.pose_with_covariance.pose.position.x);
    }
}
