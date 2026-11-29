// The perception chain over the slice of the Isuzu bag: the concatenated cloud of the bag through the crop box filter, the
// ground filter and the voxel grid based clustering, each node on its own harness with the parameter file of the system
// (config/), the output of one the input of the next. What each stage sends is checked against what the stage means (the
// box is empty, the ground is gone, a cluster is a cluster), and against the numbers of the recording, within the margin
// of another libm; and the whole chain repeats to the bit.

#include "autoware_crop_box_filter/crop_box_filter_node.h"
#include "autoware_euclidean_cluster/cluster_node.h"
#include "autoware_shape_estimation/shape_estimation_node.h"
#include "autoware_ground_filter/ground_filter_node.h"
#include "replay_support.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

using autoware_test::stepAt;
using hypha::testing::McapReplay;
using hypha::testing::StepHarness;
using PointCloud2 = sensor_msgs::PointCloud2;
using Objects = tier4_perception_msgs::DetectedObjectsWithFeature;

/// The cloud of the bag, as the crop box filter sends it, one for each cloud of the slice. The clouds are read from the
/// file (McapReplay feeds the ports of messages, a port of views is delivered by hand) and delivered at their log times.
std::vector<PointCloud2> crop(std::vector<PointCloud2>& inputs)
{
    hypha::Node                              session("autoware_replay_crop", autoware_test::config("crop_box_filter.toml"));
    autoware_crop_box_filter::CropBoxFilterNode node;
    StepHarness                              harness(node);
    McapReplay                               reader(autoware_test::kFixture, hypha::Hz(10.0));

    std::vector<PointCloud2> out;
    for (const auto& item : reader.read<PointCloud2>("/sensing/lidar/concatenated/pointcloud")) {
        inputs.push_back(item.message);
        harness.deliver(node.input, std::vector<PointCloud2>{item.message}, item.logTime);
        harness.step(node, stepAt(item.logTime.nanos() + 20'000'000));
        for (const PointCloud2& cloud : harness.sent(node.output)) {
            out.push_back(cloud);
        }
    }
    return out;
}

std::vector<PointCloud2> ground(const std::vector<PointCloud2>& clouds)
{
    hypha::Node                                 session("autoware_replay_ground", autoware_test::config("ground_filter.toml"));
    autoware_ground_filter::GroundFilterNode node;
    StepHarness                              harness(node);
    std::vector<PointCloud2>                 out;
    int64_t                                  at = 1'656'075'306'000'000'000LL;
    for (const PointCloud2& cloud : clouds) {
        harness.deliver(node.input, std::vector<PointCloud2>{cloud}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 20'000'000));
        for (const PointCloud2& result : harness.sent(node.output)) {
            out.push_back(result);
        }
        at += 100'000'000;
    }
    return out;
}

std::vector<Objects> cluster(const std::vector<PointCloud2>& clouds)
{
    hypha::Node session("autoware_replay_cluster", autoware_test::config("voxel_grid_based_euclidean_cluster.toml"));
    autoware_euclidean_cluster::VoxelGridBasedEuclideanClusterNode node;
    StepHarness harness(node);
    std::vector<Objects> out;
    int64_t              at = 1'656'075'306'000'000'000LL;
    for (const PointCloud2& cloud : clouds) {
        harness.deliver(node.input, std::vector<PointCloud2>{cloud}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 20'000'000));
        for (const Objects& result : harness.sent(node.output)) {
            out.push_back(result);
        }
        at += 100'000'000;
    }
    return out;
}

std::vector<Objects> estimate(const std::vector<Objects>& clusters)
{
    hypha::Node                                          session("autoware_replay_shape", autoware_test::config("shape_estimation.toml"));
    autoware_shape_estimation::ShapeEstimationNode node;
    StepHarness                                    harness(node);
    std::vector<Objects>                           out;
    int64_t                                        at = 1'656'075'306'000'000'000LL;
    for (const Objects& objects : clusters) {
        harness.deliver(node.input, std::vector<Objects>{objects}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 20'000'000));
        for (const Objects& result : harness.sent(node.objects)) {
            out.push_back(result);
        }
        at += 100'000'000;
    }
    return out;
}

size_t pointsOf(const PointCloud2& cloud)
{
    return static_cast<size_t>(cloud.width) * cloud.height;
}

struct Point
{
    float x, y, z;
};

Point pointAt(const PointCloud2& cloud, size_t index)
{
    Point point;
    std::memcpy(&point, cloud.data.data() + index * cloud.point_step, sizeof(Point));
    return point;
}

struct Chain
{
    std::vector<PointCloud2> inputs, cropped, obstacles;
    std::vector<Objects>     objects;
    std::vector<Objects>     shaped;
};

Chain runChain()
{
    Chain chain;
    chain.cropped = crop(chain.inputs);
    chain.obstacles = ground(chain.cropped);
    chain.objects = cluster(chain.obstacles);
    chain.shaped = estimate(chain.objects);
    return chain;
}

TEST(AutowarePerceptionReplay, EachCloudOfTheBagIsAClusteredScene)
{
    const Chain chain = runChain();
    ASSERT_EQ(chain.inputs.size(), 5U);
    ASSERT_EQ(chain.cropped.size(), 5U);
    ASSERT_EQ(chain.obstacles.size(), 5U);
    ASSERT_EQ(chain.objects.size(), 5U);

    for (size_t i = 0; i < 5; ++i) {
        const PointCloud2& in = chain.inputs[i];
        const PointCloud2& cropped = chain.cropped[i];
        const PointCloud2& obstacles = chain.obstacles[i];
        const Objects&     objects = chain.objects[i];
        std::printf("cloud %zu: %zu points, cropped %zu, obstacles %zu, %zu clusters\n", i, pointsOf(in), pointsOf(cropped),
                    pointsOf(obstacles), objects.feature_objects.size());

        // the box of the vehicle is cut out: the points are fewer, and none is inside the box
        EXPECT_LT(pointsOf(cropped), pointsOf(in));
        EXPECT_GT(pointsOf(cropped), pointsOf(in) / 2);
        for (size_t k = 0; k < pointsOf(cropped); ++k) {
            const Point p = pointAt(cropped, k);
            ASSERT_FALSE(p.x > -3.0F && p.x < 3.0F && p.y > -1.5F && p.y < 1.5F) << "point " << k << " of cloud " << i;
        }
        EXPECT_EQ(cropped.header.frame_id, "base_link");
        EXPECT_EQ(cropped.header.stamp.secs, in.header.stamp.secs);
        EXPECT_EQ(cropped.header.stamp.nsecs, in.header.stamp.nsecs);

        // the ground is gone, the obstacles are still there
        EXPECT_LT(pointsOf(obstacles), pointsOf(cropped));
        EXPECT_GT(pointsOf(obstacles), 100U);
        EXPECT_EQ(obstacles.header.frame_id, "base_link");

        // the clusters: with the header of the cloud, each of at least min_points_per_cluster points, none of them an
        // object of nothing, and the centroid inside the points' bounding box
        EXPECT_EQ(objects.header.stamp.secs, in.header.stamp.secs);
        EXPECT_FALSE(objects.feature_objects.empty());
        size_t clustered = 0;
        for (const auto& object : objects.feature_objects) {
            const size_t points = pointsOf(object.feature.cluster);
            EXPECT_GE(points, 10U);
            clustered += points;
            float lo[3] = {1e9F, 1e9F, 1e9F}, hi[3] = {-1e9F, -1e9F, -1e9F};
            for (size_t k = 0; k < points; ++k) {
                const Point p = pointAt(object.feature.cluster, k);
                lo[0] = std::min(lo[0], p.x); hi[0] = std::max(hi[0], p.x);
                lo[1] = std::min(lo[1], p.y); hi[1] = std::max(hi[1], p.y);
                lo[2] = std::min(lo[2], p.z); hi[2] = std::max(hi[2], p.z);
            }
            const auto& c = object.object.kinematics.pose_with_covariance.pose.position;
            EXPECT_GE(c.x, lo[0] - 1e-3); EXPECT_LE(c.x, hi[0] + 1e-3);
            EXPECT_GE(c.y, lo[1] - 1e-3); EXPECT_LE(c.y, hi[1] + 1e-3);
        }
        EXPECT_LE(clustered, pointsOf(obstacles));
    }
}

std::vector<size_t> sizesOf(const Objects& objects)
{
    std::vector<size_t> sizes;
    for (const auto& object : objects.feature_objects) {
        sizes.push_back(pointsOf(object.feature.cluster));
    }
    std::sort(sizes.begin(), sizes.end());
    return sizes;
}

// The crop and the ground filter repeat to the bit. The clustering shuffles the points with an engine that is static (seed
// 42, once for the process: upstream), and keeps at most large_cluster_max_points_per_voxel of the points of a voxel of a large
// cluster in the order of the shuffle: the second run of a process takes the next of the sequence, so it keeps other points of
// those voxels. The clusters are the same ones: as many, of the same sizes.
TEST(AutowarePerceptionReplay, EveryClusterGetsAShapeAndAPose)
{
    const Chain chain = runChain();
    ASSERT_EQ(chain.shaped.size(), 5U);
    size_t boxes = 0, cylinders = 0, polygons = 0;
    for (size_t i = 0; i < 5; ++i) {
        const Objects& shaped = chain.shaped[i];
        // all the clusters stay objects, in their order, with their points
        ASSERT_EQ(shaped.feature_objects.size(), chain.objects[i].feature_objects.size()) << "cloud " << i;
        EXPECT_EQ(shaped.header.stamp.secs, chain.objects[i].header.stamp.secs);
        for (size_t k = 0; k < shaped.feature_objects.size(); ++k) {
            const auto& object = shaped.feature_objects[k].object;
            EXPECT_EQ(pointsOf(shaped.feature_objects[k].feature.cluster), pointsOf(chain.objects[i].feature_objects[k].feature.cluster));
            const auto& d = object.shape.dimensions;
            EXPECT_TRUE(std::isfinite(d.x) && std::isfinite(d.y) && std::isfinite(d.z));
            EXPECT_GT(d.z, 0.0) << "cloud " << i << " object " << k;
            const auto& position = object.kinematics.pose_with_covariance.pose.position;
            EXPECT_TRUE(std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z));
            switch (object.shape.type) {
                case autoware_perception_msgs::Shape::BOUNDING_BOX: ++boxes; EXPECT_GT(d.x, 0.0); EXPECT_GT(d.y, 0.0); break;
                case autoware_perception_msgs::Shape::CYLINDER: ++cylinders; break;
                default: ++polygons; EXPECT_GE(object.shape.footprint.points.size(), 3U); break;
            }
        }
    }
    std::printf("shapes: %zu boxes, %zu cylinders, %zu polygons\n", boxes, cylinders, polygons);
    EXPECT_GT(boxes + cylinders + polygons, 400U);
}

TEST(AutowarePerceptionReplay, TheChainRepeatsTheSameClusters)
{
    const Chain first = runChain();
    const Chain second = runChain();
    ASSERT_EQ(first.objects.size(), second.objects.size());
    for (size_t i = 0; i < first.objects.size(); ++i) {
        ASSERT_EQ(first.cropped[i].data, second.cropped[i].data) << "cloud " << i;
        ASSERT_EQ(first.obstacles[i].data, second.obstacles[i].data) << "cloud " << i;
        ASSERT_EQ(sizesOf(first.objects[i]), sizesOf(second.objects[i])) << "cloud " << i;
    }
}

// The numbers of the recording (macOS arm64), with the margin of another libm and compiler: a parameter or a core that
// changes moves them at once.
TEST(AutowarePerceptionReplay, TheNumbersAreTheOnesOfTheRecording)
{
    const Chain chain = runChain();
    const size_t obstacles[] = {13942, 16902, 17107, 17705, 17293};
    const size_t clusters[] = {105, 142, 139, 153, 150};
    ASSERT_EQ(chain.objects.size(), 5U);
    for (size_t i = 0; i < 5; ++i) {
        EXPECT_NEAR(static_cast<double>(pointsOf(chain.obstacles[i])), static_cast<double>(obstacles[i]), 0.03 * static_cast<double>(obstacles[i])) << "cloud " << i;
        EXPECT_NEAR(static_cast<double>(chain.objects[i].feature_objects.size()), static_cast<double>(clusters[i]), 0.05 * static_cast<double>(clusters[i])) << "cloud " << i;
    }
}

}  // namespace
