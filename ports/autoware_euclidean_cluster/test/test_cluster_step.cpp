// The step without a bus: hypha::testing::StepHarness runs ClusterNode::step() on the clouds the test delivers, for both
// nodes (the euclidean_cluster and the voxel_grid_based_euclidean_cluster) with their shipped parameter files.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware_euclidean_cluster/cluster_node.h"

#include <gtest/gtest.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace {

using autoware_euclidean_cluster::ClusterNode;
using autoware_euclidean_cluster::EuclideanClustering;
using autoware_euclidean_cluster::VoxelGridBasedClustering;
using hypha::Time;
using PointCloud2 = sensor_msgs::PointCloud2;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

/// A blob of `n` x `n` points, 0.05 m apart, at (cx, cy): one cluster under the tolerance of 0.7 m.
void addBlob(pcl::PointCloud<pcl::PointXYZ>& cloud, float cx, float cy, int n, float z = 0.5F)
{
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            cloud.push_back(pcl::PointXYZ(cx + 0.05F * static_cast<float>(i), cy + 0.05F * static_cast<float>(j), z));
        }
    }
}

PointCloud2 asMessage(const pcl::PointCloud<pcl::PointXYZ>& cloud)
{
    PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = "base_link";
    message.header.stamp.secs = 20;
    message.header.stamp.nsecs = 7;
    return message;
}

/// Three blobs far apart (10 m), of 100, 144 and 64 points, and one point on its own.
PointCloud2 makeScene()
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    addBlob(cloud, 5.0F, 0.0F, 10);
    addBlob(cloud, 15.0F, 0.0F, 12);
    addBlob(cloud, 5.0F, 10.0F, 8);
    cloud.push_back(pcl::PointXYZ(-20.0F, -20.0F, 0.5F));
    return asMessage(cloud);
}

template <typename Node>
struct Rig
{
    Rig() : configuration(path()), node(), harness(node) {}

    static std::string path();

    std::vector<tier4_perception_msgs::DetectedObjectsWithFeature> send(const PointCloud2& cloud)
    {
        harness.deliver(node.input, std::vector<PointCloud2>{cloud}, Time::fromNanos(at));
        harness.step(node, stepAt(at + 10 * kMilli));
        at += 100 * kMilli;
        return harness.sent(node.output);
    }

    int64_t                     at = kStart;
    hypha::ConfigContext        configuration;
    Node                        node;
    hypha::testing::StepHarness harness;
};

template <>
std::string Rig<ClusterNode<EuclideanClustering>>::path() { return EUCLIDEAN_CLUSTER_TEST_CONFIG; }
template <>
std::string Rig<ClusterNode<VoxelGridBasedClustering>>::path() { return VOXEL_GRID_CLUSTER_TEST_CONFIG; }

template <typename Node>
class ClusterStep : public ::testing::Test
{
};

using Nodes = ::testing::Types<ClusterNode<EuclideanClustering>, ClusterNode<VoxelGridBasedClustering>>;
TYPED_TEST_SUITE(ClusterStep, Nodes);

std::vector<size_t> sizesOf(const tier4_perception_msgs::DetectedObjectsWithFeature& objects)
{
    std::vector<size_t> sizes;
    for (const auto& object : objects.feature_objects) {
        sizes.push_back(static_cast<size_t>(object.feature.cluster.width) * object.feature.cluster.height);
    }
    std::sort(sizes.begin(), sizes.end());
    return sizes;
}

}  // namespace

TYPED_TEST(ClusterStep, EachBlobIsOneObjectAndAPointOnItsOwnIsNoCluster)
{
    Rig<TypeParam> rig;
    const auto     sent = rig.send(makeScene());
    ASSERT_EQ(sent.size(), 1U);
    const auto& objects = sent[0];
    // the point alone is under min_points_per_cluster (10); the blobs are clusters
    ASSERT_EQ(objects.feature_objects.size(), 3U);
    EXPECT_EQ(objects.header.frame_id, "base_link");
    EXPECT_EQ(objects.header.stamp.secs, 20U);
    EXPECT_EQ(objects.header.stamp.nsecs, 7U);

    // the voxel grid keeps the points of a voxel, so the sizes are the blobs' as they are
    const auto sizes = sizesOf(objects);
    size_t     total = 0;
    for (const size_t size : sizes) {
        total += size;
    }
    EXPECT_EQ(total, 100U + 144U + 64U);
    EXPECT_EQ(sizes.front(), 64U);
    EXPECT_EQ(sizes.back(), 144U);

    for (const auto& object : objects.feature_objects) {
        // the object is UNKNOWN with probability 1, at the centroid of its points
        ASSERT_EQ(object.object.classification.size(), 1U);
        EXPECT_EQ(object.object.classification[0].label, autoware_perception_msgs::ObjectClassification::UNKNOWN);
        EXPECT_FLOAT_EQ(object.object.classification[0].probability, 1.0F);
        EXPECT_EQ(object.feature.cluster.header.frame_id, "base_link");
        const double x = object.object.kinematics.pose_with_covariance.pose.position.x;
        const double y = object.object.kinematics.pose_with_covariance.pose.position.y;
        const size_t points = static_cast<size_t>(object.feature.cluster.width) * object.feature.cluster.height;
        if (points == 64U) {
            EXPECT_NEAR(x, 5.0 + 0.05 * 3.5, 0.01);
            EXPECT_NEAR(y, 10.0 + 0.05 * 3.5, 0.01);
        } else if (points == 144U) {
            EXPECT_NEAR(x, 15.0 + 0.05 * 5.5, 0.01);
            EXPECT_NEAR(y, 0.0 + 0.05 * 5.5, 0.01);
        }
    }
}

TYPED_TEST(ClusterStep, ABlobIsOneClusterWhateverTheToleranceKeepsTogetherAndSeparatedBlobsAreNot)
{
    Rig<TypeParam> rig;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    addBlob(cloud, 0.0F, 0.0F, 10);
    addBlob(cloud, 0.6F, 0.0F, 10);    // 0.1 m from the first blob's edge: one cluster
    const auto together = rig.send(asMessage(cloud));
    ASSERT_EQ(together.size(), 1U);
    EXPECT_EQ(together[0].feature_objects.size(), 1U);

    pcl::PointCloud<pcl::PointXYZ> apart;
    addBlob(apart, 0.0F, 0.0F, 10);
    addBlob(apart, 3.0F, 0.0F, 10);    // 2.5 m: two
    const auto separate = rig.send(asMessage(apart));
    ASSERT_EQ(separate.size(), 1U);
    EXPECT_EQ(separate[0].feature_objects.size(), 2U);
}

TYPED_TEST(ClusterStep, AnEmptyCloudIsAnEmptyListOfObjectsWithItsHeader)
{
    Rig<TypeParam> rig;
    PointCloud2    empty;
    empty.header.frame_id = "base_link";
    empty.header.stamp.secs = 21;
    const auto sent = rig.send(empty);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_TRUE(sent[0].feature_objects.empty());
    EXPECT_EQ(sent[0].header.frame_id, "base_link");
    EXPECT_EQ(sent[0].header.stamp.secs, 21U);
    EXPECT_EQ(rig.node.emptyClouds(), 1U);
}

TYPED_TEST(ClusterStep, TheDiagnosticsCountTheCloudsAndTheClustersOfTheLastOne)
{
    Rig<TypeParam> rig;
    rig.send(makeScene());
    rig.send(makeScene());
    EXPECT_EQ(rig.node.cloudsProcessed(), 2U);
    EXPECT_EQ(rig.node.lastClusterCount(), 3U);

    // the diagnostics leave once the period (1 s) has passed
    std::string message;
    int         level = -1;
    std::vector<std::string> keys;
    for (int i = 1; i <= 15; ++i) {
        rig.harness.step(rig.node, stepAt(rig.at + i * 100 * kMilli));
        for (const auto& array : rig.harness.sent(rig.node.diagnostics)) {
            for (const auto& status : array.status) {
                level = status.level;
                message = status.message;
                keys.clear();
                for (const auto& value : status.values) {
                    keys.push_back(value.key + "=" + value.value);
                }
            }
        }
    }
    EXPECT_EQ(level, diagnostic_msgs::DiagnosticStatus::OK) << message;
    ASSERT_EQ(keys.size(), 3U);
    EXPECT_EQ(keys[0], "clouds_processed=2");
    EXPECT_EQ(keys[2], "clusters_of_last_cloud=3");
}

TYPED_TEST(ClusterStep, TheDebugCloudHasEveryClusterPointAndTheClustersMessageOfTheProcessingTimesIsSent)
{
    Rig<TypeParam> rig;
    rig.send(makeScene());
    EXPECT_EQ(rig.harness.sent(rig.node.debug_processing_time_ms).size(), 1U);
    EXPECT_EQ(rig.harness.sent(rig.node.debug_cyclic_time_ms).size(), 1U);
    ASSERT_EQ(rig.harness.sent(rig.node.debug_pipeline_latency_ms).size(), 1U);
    // the cloud was sent at 20.000007 s and the step ran at 20.01 s of the host clock: the latency is the difference
    EXPECT_GE(rig.harness.sent(rig.node.debug_pipeline_latency_ms)[0].data, 0.0);

    const auto debug = rig.harness.sent(rig.node.debug_clusters);
    if (!debug.empty()) {
        EXPECT_EQ(static_cast<size_t>(debug[0].width) * debug[0].height, 100U + 144U + 64U);
        EXPECT_EQ(debug[0].fields.size(), 4U);   // x, y, z, rgb
    }
}
