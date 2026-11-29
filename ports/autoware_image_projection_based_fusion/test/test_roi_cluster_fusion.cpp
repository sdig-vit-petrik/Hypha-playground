// The fusion on a camera made by hand: 640 x 480, fx = fy = 500, the centre at (320, 240), no distortion, the camera at the origin looking
// along z. A cluster of points at 10 m with a footprint of 2 m x 1 m projects to the box (270, 215) 100 x 50.

#include "autoware/image_projection_based_fusion/roi_cluster_fusion.hpp"

#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <memory>

namespace {

namespace fusion = autoware::image_projection_based_fusion;
using autoware_perception_msgs::msg::ObjectClassification;
using fusion::ClusterMsgType;
using fusion::DetectedObjectWithFeature;

sensor_msgs::msg::CameraInfo cameraInfo()
{
    sensor_msgs::msg::CameraInfo info;
    info.width = 640;
    info.height = 480;
    info.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
    info.D.assign(5, 0.0);
    info.K = {500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0};
    info.R = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.P = {500.0, 0.0, 320.0, 0.0, 0.0, 500.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    return info;
}

fusion::RoiClusterFusionParameters parameters()
{
    fusion::RoiClusterFusionParameters p;  // upstream's roi_cluster_fusion.param.yaml
    p.iou_threshold = {0.1F, 0.65F, 0.65F, 0.65F, 0.65F, 0.65F, 0.65F, 0.2F, 0.1F, 0.1F};
    p.only_allow_inside_cluster = true;
    p.remove_unknown = true;
    p.pedestrian_size_params = {true, 0.3, 1.0};
    return p;
}

/// A cluster of a box of points: x from @p x0 to @p x1 (the camera's right), y of -0.5 to 0.5 (down), at the depth @p z.
DetectedObjectWithFeature cluster(float x0, float x1, float z, float y0 = -0.5F, float y1 = 0.5F)
{
    DetectedObjectWithFeature object;
    object.object.classification.push_back(ObjectClassification());  // UNKNOWN, as the clustering sends it
    object.object.classification.back().probability = 1.0F;
    object.object.kinematics.pose_with_covariance.pose.position.x = 0.5F * (x0 + x1);
    object.object.kinematics.pose_with_covariance.pose.position.z = z;
    sensor_msgs::PointCloud2Modifier modifier(object.feature.cluster);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(25);
    sensor_msgs::PointCloud2Iterator<float> x(object.feature.cluster, "x"), y(object.feature.cluster, "y"), zi(object.feature.cluster, "z");
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j, ++x, ++y, ++zi) {
            *x = x0 + (x1 - x0) * static_cast<float>(i) / 4.0F;
            *y = y0 + (y1 - y0) * static_cast<float>(j) / 4.0F;
            *zi = z;
        }
    }
    return object;
}

/// A ROI of the detector: the box, the class and the existence probability.
DetectedObjectWithFeature roi(int x, int y, int w, int h, uint8_t label, float probability)
{
    DetectedObjectWithFeature object;
    object.feature.roi.x_offset = static_cast<uint32_t>(x);
    object.feature.roi.y_offset = static_cast<uint32_t>(y);
    object.feature.roi.width = static_cast<uint32_t>(w);
    object.feature.roi.height = static_cast<uint32_t>(h);
    ObjectClassification classification;
    classification.label = label;
    classification.probability = 1.0F;
    object.object.classification.push_back(classification);
    object.object.existence_probability = probability;
    return object;
}

struct Rig
{
    explicit Rig(fusion::RoiClusterFusionParameters p = parameters())
    : fusion(p), projection(cameraInfo(), 1.0F, 1.0F, false, false)
    {
        projection.initialize();
    }

    ClusterMsgType run(const ClusterMsgType& clusters, const ClusterMsgType& rois)
    {
        ClusterMsgType processing = clusters;
        fusion.preprocess(processing);
        fusion.fuse_on_single_image(clusters, projection, Eigen::Affine3d::Identity(), rois, processing);
        ClusterMsgType out;
        fusion.postprocess(processing, out);
        return out;
    }

    fusion::RoiClusterFusion fusion;
    fusion::CameraProjection projection;
};

uint8_t labelOf(const DetectedObjectWithFeature& object)
{
    return object.object.classification.front().label;
}

}  // namespace

TEST(RoiClusterFusion, AClusterInsideAMatchingRoiTakesItsLabel)
{
    Rig rig;
    ClusterMsgType clusters, rois;
    clusters.feature_objects.push_back(cluster(-1.0F, 1.0F, 10.0F));  // projects to (270, 215) 100 x 50
    rois.feature_objects.push_back(roi(272, 217, 96, 46, ObjectClassification::TRUCK, 0.8F));
    const ClusterMsgType out = rig.run(clusters, rois);
    ASSERT_EQ(out.feature_objects.size(), 1U);
    EXPECT_EQ(labelOf(out.feature_objects[0]), ObjectClassification::TRUCK);
    EXPECT_FLOAT_EQ(out.feature_objects[0].object.existence_probability, 0.8F);
    EXPECT_EQ(out.feature_objects[0].feature.cluster.data.size(), clusters.feature_objects[0].feature.cluster.data.size());
}

TEST(RoiClusterFusion, AClusterNoRoiLabelledIsDroppedAsUnknown)
{
    Rig rig;
    ClusterMsgType clusters, rois;
    clusters.feature_objects.push_back(cluster(-1.0F, 1.0F, 10.0F));
    clusters.feature_objects.push_back(cluster(3.0F, 5.0F, 10.0F));  // (470, 215): no ROI there
    rois.feature_objects.push_back(roi(272, 217, 96, 46, ObjectClassification::CAR, 0.9F));
    const ClusterMsgType out = rig.run(clusters, rois);
    ASSERT_EQ(out.feature_objects.size(), 1U);
    EXPECT_EQ(labelOf(out.feature_objects[0]), ObjectClassification::CAR);

    // with remove_unknown off, both stay, the second UNKNOWN
    fusion::RoiClusterFusionParameters keep = parameters();
    keep.remove_unknown = false;
    Rig keeper(keep);
    const ClusterMsgType both = keeper.run(clusters, rois);
    ASSERT_EQ(both.feature_objects.size(), 2U);
    EXPECT_EQ(labelOf(both.feature_objects[1]), ObjectClassification::UNKNOWN);
}

TEST(RoiClusterFusion, ARoiThatOverlapsLessThanTheThresholdOfItsClassLabelsNothing)
{
    Rig rig;
    ClusterMsgType clusters, rois;
    clusters.feature_objects.push_back(cluster(-1.0F, 1.0F, 10.0F));  // 270..370 x 215..265
    // a CAR ROI that covers a third of the cluster's box, and lies inside it: IoU 0.3 < 0.65
    rois.feature_objects.push_back(roi(300, 230, 40, 25, ObjectClassification::CAR, 0.9F));
    EXPECT_TRUE(rig.run(clusters, rois).feature_objects.empty());
}

TEST(RoiClusterFusion, TheRoiWithTheHigherExistenceProbabilityWins)
{
    Rig rig;
    ClusterMsgType clusters, rois;
    clusters.feature_objects.push_back(cluster(-1.0F, 1.0F, 10.0F));
    rois.feature_objects.push_back(roi(272, 217, 96, 46, ObjectClassification::CAR, 0.6F));
    rois.feature_objects.push_back(roi(271, 216, 98, 48, ObjectClassification::BUS, 0.9F));
    const ClusterMsgType out = rig.run(clusters, rois);
    ASSERT_EQ(out.feature_objects.size(), 1U);
    EXPECT_EQ(labelOf(out.feature_objects[0]), ObjectClassification::BUS);
    EXPECT_FLOAT_EQ(out.feature_objects[0].object.existence_probability, 0.9F);
}

TEST(RoiClusterFusion, ACloudBehindTheCameraProjectsNowhere)
{
    Rig rig;
    ClusterMsgType clusters, rois;
    clusters.feature_objects.push_back(cluster(-1.0F, 1.0F, -10.0F));
    rois.feature_objects.push_back(roi(272, 217, 96, 46, ObjectClassification::CAR, 0.9F));
    EXPECT_TRUE(rig.run(clusters, rois).feature_objects.empty());
}

TEST(RoiClusterFusion, AClusterBeyondTheFusionDistanceIsLeftOut)
{
    fusion::RoiClusterFusionParameters near = parameters();
    near.fusion_distance = 5.0;  // the distance is of the (x, y) of the object's pose: it is put 8 m off below
    Rig rig(near);
    ClusterMsgType clusters, rois;
    clusters.feature_objects.push_back(cluster(-1.0F, 1.0F, 10.0F));
    clusters.feature_objects.back().object.kinematics.pose_with_covariance.pose.position.x = 8.0F;
    rois.feature_objects.push_back(roi(272, 217, 96, 46, ObjectClassification::CAR, 0.9F));
    EXPECT_TRUE(rig.run(clusters, rois).feature_objects.empty());
}

TEST(RoiClusterFusion, APedestrianRoiOnAClusterOfAVehicleSizeIsNotUsed)
{
    Rig rig;
    ClusterMsgType clusters, rois;
    clusters.feature_objects.push_back(cluster(-1.0F, 1.0F, 10.0F));  // 2.0 m x 1.0 m in x and y: wider than 1.0 in x
    rois.feature_objects.push_back(roi(272, 217, 96, 46, ObjectClassification::PEDESTRIAN, 0.9F));
    EXPECT_TRUE(rig.run(clusters, rois).feature_objects.empty());
    // a pedestrian-sized cluster (0.5 m x 0.5 m) is used
    ClusterMsgType small;
    small.feature_objects.push_back(cluster(-0.25F, 0.25F, 10.0F, -0.25F, 0.25F));
    ClusterMsgType person;
    person.feature_objects.push_back(roi(307, 227, 28, 28, ObjectClassification::PEDESTRIAN, 0.9F));
    const ClusterMsgType out = rig.run(small, person);
    ASSERT_EQ(out.feature_objects.size(), 1U);
    EXPECT_EQ(labelOf(out.feature_objects[0]), ObjectClassification::PEDESTRIAN);
}
