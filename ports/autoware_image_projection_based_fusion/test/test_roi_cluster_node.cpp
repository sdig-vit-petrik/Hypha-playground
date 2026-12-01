// The node on the harness: the clusters of a lidar in base_link and the ROIs of two cameras (a and b), looking along the x of base_link
// (their optical frames are static, the usual REP 103 rotation), with the parameters of autoware_roi_cluster_fusion_test.toml: a
// window of 40 ms around the stamp of the clusters, a wait of 150 ms from their arrival.

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_image_projection_based_fusion/roi_cluster_fusion_node.h"

#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <memory>

namespace {

using autoware_image_projection_based_fusion::RoiClusterFusionNode;
using hypha::Time;
using Objects = RoiClusterFusionNode::Objects;
using CameraInfo = RoiClusterFusionNode::CameraInfo;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;
constexpr int kStampSecs = 1656075302;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

CameraInfo cameraInfo()
{
    CameraInfo info;
    info.width = 640;
    info.height = 480;
    info.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
    info.D.assign(5, 0.0);
    info.K = {500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0};
    info.R = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.P = {500.0, 0.0, 320.0, 0.0, 0.0, 500.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    return info;
}

geometry_msgs::TransformStamped opticalFrame(const std::string& child)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = "base_link";
    transform.child_frame_id = child;
    // the optical frame (z forward, x right, y down) of a camera that looks along the x of base_link
    transform.transform.rotation.x = -0.5;
    transform.transform.rotation.y = 0.5;
    transform.transform.rotation.z = -0.5;
    transform.transform.rotation.w = 0.5;
    return transform;
}

/// A cluster in base_link: 10 m ahead, from the left (y) edge @p y0 to @p y1 (a box of 2 m x 1 m seen from the camera), 25 points.
tier4_perception_msgs::DetectedObjectWithFeature cluster(float y0, float y1)
{
    tier4_perception_msgs::DetectedObjectWithFeature object;
    object.object.classification.emplace_back();
    object.object.classification.back().probability = 1.0F;
    object.object.kinematics.pose_with_covariance.pose.position.x = 10.0F;
    object.object.kinematics.pose_with_covariance.pose.position.y = 0.5F * (y0 + y1);
    sensor_msgs::PointCloud2Modifier modifier(object.feature.cluster);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(25);
    sensor_msgs::PointCloud2Iterator<float> x(object.feature.cluster, "x"), y(object.feature.cluster, "y"), z(object.feature.cluster, "z");
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j, ++x, ++y, ++z) {
            *x = 10.0F;
            *y = y0 + (y1 - y0) * static_cast<float>(i) / 4.0F;
            *z = -0.5F + static_cast<float>(j) / 4.0F;
        }
    }
    return object;
}

/// The clusters of the lidar: a box on the left of the image and one on the right. In the pixels of the cameras: x = 320 - 500 * y / 10,
/// so y in [1, 3] of base_link is x in [170, 270] and y in [-3, -1] is x in [370, 470]; z in [-0.5, 0.5] is y in [215, 265].
Objects lidar(int nanos)
{
    Objects clusters;
    clusters.header.frame_id = "base_link";
    clusters.header.stamp.secs = kStampSecs;
    clusters.header.stamp.nsecs = static_cast<uint32_t>(nanos);
    clusters.feature_objects.push_back(cluster(1.0F, 3.0F));    // the left box
    clusters.feature_objects.push_back(cluster(-3.0F, -1.0F));  // the right box
    return clusters;
}

/// The ROIs of a camera: one box of the detector over the left cluster (@p left) or the right one.
Objects rois(const std::string& frame, int nanos, bool left, uint8_t label)
{
    Objects out;
    out.header.frame_id = frame;
    out.header.stamp.secs = kStampSecs;
    out.header.stamp.nsecs = static_cast<uint32_t>(nanos);
    tier4_perception_msgs::DetectedObjectWithFeature object;
    object.feature.roi.x_offset = left ? 172 : 372;
    object.feature.roi.y_offset = 217;
    object.feature.roi.width = 96;
    object.feature.roi.height = 46;
    autoware_perception_msgs::ObjectClassification classification;
    classification.label = label;
    classification.probability = 1.0F;
    object.object.classification.push_back(classification);
    object.object.existence_probability = 0.8F;
    out.feature_objects.push_back(object);
    return out;
}

uint8_t labelOf(const tier4_perception_msgs::DetectedObjectWithFeature& object)
{
    return object.object.classification.front().label;
}

class FusionStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(FUSION_TEST_CONFIG);
        this->node = std::make_unique<RoiClusterFusionNode>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
        this->a = &this->node->cameras().front();
        this->b = &this->node->cameras().back();
    }

    void TearDown() override
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
    }

    void withTransformsAndInfos()
    {
        hypha::testing::deliverStatic(*this->harness, this->node->transforms, {opticalFrame("cam_a"), opticalFrame("cam_b")});
        this->harness->deliver(this->a->camera_info, cameraInfo(), Time::fromNanos(kStart));
        this->harness->deliver(this->b->camera_info, cameraInfo(), Time::fromNanos(kStart));
    }

    std::vector<Objects> step(int64_t offset_ms)
    {
        this->harness->step(*this->node, stepAt(kStart + offset_ms * kMilli));
        return this->harness->sent(this->node->output);
    }

    void deliverClusters(int nanos)
    {
        this->harness->deliver(this->node->clusters, std::vector<Objects>{lidar(nanos)}, Time::fromNanos(kStart));
    }
    void deliverRois(RoiClusterFusionNode::Camera* camera, const Objects& message)
    {
        this->harness->deliver(camera->rois, std::vector<Objects>{message}, Time::fromNanos(kStart));
    }

    std::unique_ptr<hypha::ConfigContext> configuration;
    std::unique_ptr<RoiClusterFusionNode> node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
    RoiClusterFusionNode::Camera* a{nullptr};
    RoiClusterFusionNode::Camera* b{nullptr};
};

}  // namespace

TEST_F(FusionStep, ClustersAndTheRoisOfBothCamerasInOneStepAreFusedAtOnce)
{
    this->withTransformsAndInfos();
    this->deliverClusters(100'000'000);
    this->deliverRois(this->a, rois("cam_a", 110'000'000, true, autoware_perception_msgs::ObjectClassification::TRUCK));
    this->deliverRois(this->b, rois("cam_b", 90'000'000, false, autoware_perception_msgs::ObjectClassification::CAR));
    const std::vector<Objects> sent = this->step(0);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent.front().feature_objects.size(), 2U);
    EXPECT_EQ(labelOf(sent.front().feature_objects[0]), autoware_perception_msgs::ObjectClassification::TRUCK);
    EXPECT_EQ(labelOf(sent.front().feature_objects[1]), autoware_perception_msgs::ObjectClassification::CAR);
    // the header of the clusters
    EXPECT_EQ(sent.front().header.frame_id, "base_link");
    EXPECT_EQ(sent.front().header.stamp.nsecs, 100'000'000U);
}

TEST_F(FusionStep, TheRoisOfTheSecondCameraThatComeInALaterStepCompleteTheGroup)
{
    this->withTransformsAndInfos();
    this->deliverClusters(100'000'000);
    this->deliverRois(this->a, rois("cam_a", 100'000'000, true, autoware_perception_msgs::ObjectClassification::TRUCK));
    EXPECT_TRUE(this->step(0).empty());  // camera b has not sent: the group waits

    this->deliverRois(this->b, rois("cam_b", 105'000'000, false, autoware_perception_msgs::ObjectClassification::BUS));
    const std::vector<Objects> sent = this->step(60);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent.front().feature_objects.size(), 2U);
    EXPECT_EQ(labelOf(sent.front().feature_objects[1]), autoware_perception_msgs::ObjectClassification::BUS);
}

TEST_F(FusionStep, AGroupThatWaitedForTheTimeoutIsFusedWithTheCamerasThatCame)
{
    this->withTransformsAndInfos();
    this->deliverClusters(100'000'000);
    this->deliverRois(this->a, rois("cam_a", 100'000'000, true, autoware_perception_msgs::ObjectClassification::TRUCK));
    EXPECT_TRUE(this->step(0).empty());
    EXPECT_TRUE(this->step(100).empty());  // 100 ms of 150
    const std::vector<Objects> sent = this->step(160);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent.front().feature_objects.size(), 1U);  // the right cluster no camera labelled: dropped as UNKNOWN
    EXPECT_EQ(labelOf(sent.front().feature_objects[0]), autoware_perception_msgs::ObjectClassification::TRUCK);
}

TEST_F(FusionStep, ARoiOutsideTheWindowOfTheStampIsNotUsed)
{
    this->withTransformsAndInfos();
    this->deliverClusters(100'000'000);
    this->deliverRois(this->a, rois("cam_a", 160'000'000, true, autoware_perception_msgs::ObjectClassification::TRUCK));  // 60 ms > 40 ms
    this->deliverRois(this->b, rois("cam_b", 100'000'000, false, autoware_perception_msgs::ObjectClassification::CAR));
    const std::vector<Objects> sent = this->step(0);
    // camera a's newest ROI is past the window: no ROI of it can still match, so the group is fused now, without it
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent.front().feature_objects.size(), 1U);
    EXPECT_EQ(labelOf(sent.front().feature_objects[0]), autoware_perception_msgs::ObjectClassification::CAR);
}

TEST_F(FusionStep, WithoutTheTransformOfACameraItsRoisAreNotUsed)
{
    hypha::testing::deliverStatic(*this->harness, this->node->transforms, {opticalFrame("cam_a")});  // no cam_b
    this->harness->deliver(this->a->camera_info, cameraInfo(), Time::fromNanos(kStart));
    this->harness->deliver(this->b->camera_info, cameraInfo(), Time::fromNanos(kStart));
    this->deliverClusters(100'000'000);
    this->deliverRois(this->a, rois("cam_a", 100'000'000, true, autoware_perception_msgs::ObjectClassification::TRUCK));
    this->deliverRois(this->b, rois("cam_b", 100'000'000, false, autoware_perception_msgs::ObjectClassification::CAR));
    const std::vector<Objects> sent = this->step(0);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent.front().feature_objects.size(), 1U);
    EXPECT_EQ(labelOf(sent.front().feature_objects[0]), autoware_perception_msgs::ObjectClassification::TRUCK);
}

TEST_F(FusionStep, WithoutTheCameraInfoOfACameraItsRoisAreNotUsed)
{
    hypha::testing::deliverStatic(*this->harness, this->node->transforms, {opticalFrame("cam_a"), opticalFrame("cam_b")});
    this->harness->deliver(this->a->camera_info, cameraInfo(), Time::fromNanos(kStart));  // no info of b
    this->deliverClusters(100'000'000);
    this->deliverRois(this->a, rois("cam_a", 100'000'000, true, autoware_perception_msgs::ObjectClassification::TRUCK));
    this->deliverRois(this->b, rois("cam_b", 100'000'000, false, autoware_perception_msgs::ObjectClassification::CAR));
    const std::vector<Objects> sent = this->step(0);
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent.front().feature_objects.size(), 1U);
    EXPECT_EQ(labelOf(sent.front().feature_objects[0]), autoware_perception_msgs::ObjectClassification::TRUCK);
}
