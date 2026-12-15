// The perception chain over the slice of the Isuzu bag: the concatenated cloud of the bag through the crop box filter, the
// ground filter, the voxel grid based clustering, the shape estimation, the feature remover and the tracker, each node on its own harness with the parameter file of the system
// (config/), the output of one the input of the next. What each stage sends is checked against what the stage means (the
// box is empty, the ground is gone, a cluster is a cluster), and against the numbers of the recording, within the margin
// of another libm; and the whole chain repeats to the bit.

#include <hypha/tf/testing.h>
#include <hypha/testing/bus.h>

#include "autoware_crop_box_filter/crop_box_filter_node.h"
#include "autoware_detected_object_feature_remover/feature_remover_node.h"
#include "autoware_multi_object_tracker/multi_object_tracker_node.h"
#include "autoware_probabilistic_occupancy_grid_map/pointcloud_based_occupancy_grid_map_node.h"
#include "autoware_euclidean_cluster/cluster_node.h"
#include "autoware_shape_estimation/shape_estimation_node.h"
#include "autoware_image_projection_based_fusion/roi_cluster_fusion_node.h"
#include "autoware_image_transport_decompressor/image_transport_decompressor_node.h"
#include "autoware_yolox/yolox_node.h"
#include "image_proc_nodes/rectify_node.h"
#include "autoware_ground_filter/ground_filter_node.h"
#include "replay_support.h"

#include <algorithm>
#include <array>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <set>

namespace {

using autoware_test::stepAt;
using hypha::testing::McapReplay;
using hypha::testing::StepHarness;
using PointCloud2 = sensor_msgs::PointCloud2;
using Objects = tier4_perception_msgs::DetectedObjectsWithFeature;
using Detections = autoware_perception_msgs::DetectedObjects;
using Tracks = autoware_perception_msgs::TrackedObjects;
using Grid = nav_msgs::OccupancyGrid;

/// The cloud of the bag, as the crop box filter sends it, one for each cloud of the slice: McapReplay feeds the crop box's port of views
/// from the file and steps it on a 10 Hz grid.
std::vector<PointCloud2> crop(std::vector<PointCloud2>& inputs)
{
    hypha::testing::Bus                              session("autoware_replay_crop", autoware_test::config("crop_box_filter.toml"));
    autoware_crop_box_filter::CropBoxFilterNode node;
    StepHarness                              harness(node);
    McapReplay                               reader(autoware_test::kFixture, hypha::Hz(10.0));
    for (const auto& item : reader.read<PointCloud2>("/sensing/lidar/concatenated/pointcloud")) {
        inputs.push_back(item.message);
    }

    McapReplay replay(autoware_test::kFixture, hypha::Hz(10.0));
    replay.feed(node.input);
    std::vector<PointCloud2> out;
    while (replay.stepDue()) {
        harness.step(node, replay.next(harness));
        for (const PointCloud2& cloud : harness.sent(node.output)) {
            out.push_back(cloud);
        }
    }
    return out;
}

std::vector<PointCloud2> ground(const std::vector<PointCloud2>& clouds)
{
    hypha::testing::Bus                                 session("autoware_replay_ground", autoware_test::config("ground_filter.toml"));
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
    hypha::testing::Bus session("autoware_replay_cluster", autoware_test::config("voxel_grid_based_euclidean_cluster.toml"));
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
    hypha::testing::Bus                                          session("autoware_replay_shape", autoware_test::config("shape_estimation.toml"));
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

std::vector<Detections> removeFeatures(const std::vector<Objects>& shaped)
{
    hypha::testing::Bus session("autoware_replay_remover", autoware_test::config("detected_object_feature_remover.toml"));
    autoware_detected_object_feature_remover::DetectedObjectFeatureRemoverNode node;
    StepHarness harness(node);
    std::vector<Detections> out;
    int64_t                 at = 1'656'075'306'000'000'000LL;
    for (const Objects& objects : shaped) {
        harness.deliver(node.input, std::vector<Objects>{objects}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 20'000'000));
        for (const Detections& result : harness.sent(node.output)) {
            out.push_back(result);
        }
        at += 100'000'000;
    }
    return out;
}

geometry_msgs::TransformStamped identity(const std::string& parent, const std::string& child)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.rotation.w = 1.0;
    return transform;
}

/// The detections through the tracker, then `idle` steps of 100 ms without one, for the tracker to take in what its latency holds back.
/// The vehicle stands in the map: the slice has no pose before its clouds end (the localization is the other test).
std::vector<Tracks> track(const std::vector<Detections>& detections, int idle)
{
    hypha::testing::Bus session("autoware_replay_tracker", autoware_test::config("multi_object_tracker.toml"));
    autoware_multi_object_tracker::MultiObjectTrackerNode node;
    StepHarness harness(node);
    hypha::testing::deliverStatic(harness, node.transforms, {identity("map", "base_link")});
    std::vector<Tracks> out;
    int64_t             at = 1'656'075'306'000'000'000LL;
    const auto          step = [&](std::vector<Detections> messages) {
        if (!messages.empty()) {
            harness.deliver(node.detectionPort(0), std::move(messages), hypha::Time::fromNanos(at));
        }
        harness.step(node, stepAt(at + 20'000'000));
        for (const Tracks& result : harness.sent(node.objects)) {
            out.push_back(result);
        }
        at += 100'000'000;
    };
    for (const Detections& message : detections) {
        step({message});
    }
    for (int i = 0; i < idle; ++i) {
        step({});
    }
    return out;
}

/// The grid map of the raw clouds of the bag and the obstacle clouds of the ground filter, one grid for each cloud, on a vehicle that stands in the
/// map (as for the tracker): the pair of a stamp arrives in one step.
std::vector<Grid> occupancyGrids(const std::vector<PointCloud2>& raw, const std::vector<PointCloud2>& obstacles)
{
    hypha::testing::Bus session("autoware_replay_grid", autoware_test::config("occupancy_grid_map.toml"));
    autoware_probabilistic_occupancy_grid_map::PointcloudBasedOccupancyGridMapNode node;
    StepHarness harness(node);
    hypha::testing::deliverStatic(harness, node.transforms, {identity("map", "base_link")});
    std::vector<Grid> out;
    int64_t           at = 1'656'075'306'000'000'000LL;
    for (size_t i = 0; i < raw.size(); ++i) {
        harness.deliver(node.raw_pointcloud, std::vector<PointCloud2>{raw[i]}, hypha::Time::fromNanos(at));
        harness.deliver(node.obstacle_pointcloud, std::vector<PointCloud2>{obstacles[i]}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 20'000'000));
        for (const Grid& result : harness.sent(node.occupancy_grid_map)) {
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
    std::vector<Detections>  detections;
    std::vector<Tracks>      tracks;
    std::vector<Grid>        grids;
};

Chain runChain()
{
    Chain chain;
    chain.cropped = crop(chain.inputs);
    chain.obstacles = ground(chain.cropped);
    chain.objects = cluster(chain.obstacles);
    chain.shaped = estimate(chain.objects);
    chain.detections = removeFeatures(chain.shaped);
    chain.tracks = track(chain.detections, 0);
    chain.grids = occupancyGrids(chain.inputs, chain.obstacles);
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
        ASSERT_EQ(first.grids[i].data, second.grids[i].data) << "grid " << i;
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
    // the first grid: the cells of the free space, the obstacles and the unknown
    ASSERT_EQ(chain.grids.size(), 5U);
    size_t free = 0, lethal = 0, unknown = 0;
    for (const int8_t cell : chain.grids[0].data) {
        free += cell == 20 ? 1 : 0;
        lethal += cell == 94 ? 1 : 0;
        unknown += cell == 50 ? 1 : 0;
    }
    EXPECT_NEAR(static_cast<double>(free), 21716.0, 0.03 * 21716.0);
    EXPECT_NEAR(static_cast<double>(lethal), 1254.0, 0.05 * 1254.0);
    EXPECT_NEAR(static_cast<double>(unknown), 67030.0, 0.03 * 67030.0);
}

TEST(AutowarePerceptionReplay, TheFeatureRemoverKeepsTheObjectsAndLeavesTheClusters)
{
    const Chain chain = runChain();
    ASSERT_EQ(chain.detections.size(), 5U);
    for (size_t i = 0; i < 5; ++i) {
        const Detections& detections = chain.detections[i];
        const Objects&    shaped = chain.shaped[i];
        EXPECT_EQ(detections.header.stamp.secs, shaped.header.stamp.secs);
        EXPECT_EQ(detections.header.stamp.nsecs, shaped.header.stamp.nsecs);
        EXPECT_EQ(detections.header.frame_id, shaped.header.frame_id);
        ASSERT_EQ(detections.objects.size(), shaped.feature_objects.size()) << "cloud " << i;
        for (size_t k = 0; k < detections.objects.size(); ++k) {
            EXPECT_EQ(detections.objects[k], shaped.feature_objects[k].object) << "cloud " << i << " object " << k;
        }
    }
}

// The tracker on the five scenes of the slice (the vehicle stands in the map for it): the tracks come in the frame of the map, one id each, and an
// object that is seen again is the same track: most of the ids of a scene are the ids of the next.
TEST(AutowarePerceptionReplay, TheTrackerFollowsTheObjectsFromScanToScan)
{
    const Chain chain = runChain();
    const std::vector<Tracks>& tracks = chain.tracks;
    ASSERT_EQ(tracks.size(), 5U);
    std::vector<std::set<std::array<uint8_t, 16>>> ids;
    for (size_t i = 0; i < tracks.size(); ++i) {
        EXPECT_EQ(tracks[i].header.frame_id, "map");
        if (i > 0) {
            EXPECT_GT(tracks[i].header.stamp.nsecs + tracks[i].header.stamp.secs * 1'000'000'000ULL,
                      tracks[i - 1].header.stamp.nsecs + tracks[i - 1].header.stamp.secs * 1'000'000'000ULL);
        }
        std::set<std::array<uint8_t, 16>> scene;
        for (const auto& track : tracks[i].objects) {
            scene.insert(track.object_id.uuid);
            EXPECT_GT(track.existence_probability, 0.0F);
            EXPECT_TRUE(std::isfinite(track.kinematics.pose_with_covariance.pose.position.x));
            EXPECT_TRUE(std::isfinite(track.kinematics.twist_with_covariance.twist.linear.x));
        }
        EXPECT_EQ(scene.size(), tracks[i].objects.size()) << "scene " << i << ": two tracks with one id";
        ids.push_back(scene);
    }
    // the objects of the scene become tracks as they are seen again, and stay: each scene has more of them, and most of the ids (8 of 10) carry on
    EXPECT_EQ(tracks[0].objects.size(), 0U);
    EXPECT_GT(tracks[4].objects.size(), 100U);
    for (size_t i = 2; i < ids.size(); ++i) {
        size_t kept = 0;
        for (const auto& id : ids[i - 1]) {
            kept += ids[i].count(id);
        }
        EXPECT_GE(kept * 10, ids[i - 1].size() * 8) << "scene " << i << " kept " << kept << " of " << ids[i - 1].size();
    }
}

// The grid map of the pairs of the slice (the vehicle stands in the map): the grid is in the frame of the map, 300 x 300 cells of 0.5 m centred on the
// vehicle, and is made of the clouds that were given: the first grid is the filter's first frame, so it holds the three values of it, and every
// obstacle point of the cloud (inside the height limits of the node, and the map) is a lethal cell.
TEST(AutowarePerceptionReplay, TheGridMapOfACloudHoldsItsObstaclesAndTheFreeSpaceOfItsRays)
{
    const Chain chain = runChain();
    ASSERT_EQ(chain.grids.size(), 5U);
    for (size_t i = 0; i < 5; ++i) {
        const Grid& grid = chain.grids[i];
        EXPECT_EQ(grid.header.frame_id, "map");
        EXPECT_EQ(grid.header.stamp.secs, chain.inputs[i].header.stamp.secs);
        EXPECT_EQ(grid.header.stamp.nsecs, chain.inputs[i].header.stamp.nsecs);
        EXPECT_EQ(grid.info.width, 300U);
        EXPECT_EQ(grid.info.height, 300U);
        EXPECT_FLOAT_EQ(grid.info.resolution, 0.5F);
        EXPECT_DOUBLE_EQ(grid.info.origin.position.x, -75.0);
        EXPECT_DOUBLE_EQ(grid.info.origin.position.y, -75.0);
        ASSERT_EQ(grid.data.size(), 300U * 300U);
    }

    // the first frame: an obstacle (lethal 255 from the unknown 128 is 242 of 255: 94), a free cell (51 of 255: 20), an unknown one (50)
    const Grid&           first = chain.grids[0];
    std::map<int, size_t> histogram;
    for (const int8_t cell : first.data) {
        ++histogram[cell];
    }
    EXPECT_EQ(histogram.size(), 3U);
    EXPECT_GT(histogram[20], 10'000U);   // the free space of the rays
    EXPECT_GT(histogram[94], 500U);      // the obstacles
    EXPECT_GT(histogram[50], histogram[20]);

    // A lethal cell is where an obstacle point is: each bin of the rays (a tenth of a degree by half a metre) marks the cell of its nearest point,
    // so the lethal cells are cells with obstacle points, and most of the cells with obstacle points are lethal.
    std::vector<bool>  has_point(300 * 300, false);
    const PointCloud2& obstacles = chain.obstacles[0];
    for (size_t k = 0; k < pointsOf(obstacles); ++k) {
        const Point point = pointAt(obstacles, k);
        if (!(point.z >= -1.0F && point.z <= 2.0F)) {
            continue;   // the height filter of the node
        }
        const float column = std::floor((point.x + 75.0F) * 2.0F);
        const float row = std::floor((point.y + 75.0F) * 2.0F);
        if (column >= 0.0F && column < 300.0F && row >= 0.0F && row < 300.0F) {
            has_point[static_cast<size_t>(row) * 300 + static_cast<size_t>(column)] = true;
        }
    }
    size_t lethal_cells = 0, lethal_with_point = 0, cells_with_points = 0;
    for (size_t i = 0; i < first.data.size(); ++i) {
        cells_with_points += has_point[i] ? 1 : 0;
        if (first.data[i] == 94) {
            ++lethal_cells;
            lethal_with_point += has_point[i] ? 1 : 0;
        }
    }
    EXPECT_EQ(lethal_with_point, lethal_cells);
    EXPECT_GT(cells_with_points, 1000U);
    EXPECT_GE(lethal_cells * 100, cells_with_points * 90);

    // the vehicle stands, so what the first frame saw is seen again: the obstacles that stay are lethal with the evidence of two frames (99)
    size_t again = 0;
    for (const int8_t cell : chain.grids[1].data) {
        again += cell == 99 ? 1 : 0;
    }
    EXPECT_GT(again, 300U);
}

}  // namespace

// The cameras of the slice label the clusters: each camera's JPEG images through the decompressor, the rectification and the detector (YOLOX with the
// real weights), the ROIs and the clusters of the lidar through the fusion with the static transforms of the bag, and the labelled clusters through
// the shape estimation.
namespace camera {

using sensor_msgs::CameraInfo;
using sensor_msgs::CompressedImage;
using sensor_msgs::Image;

std::string topicOf(int index, const char* what)
{
    return "/lucid_vision/camera_" + std::to_string(index) + "/" + what;
}

std::vector<CompressedImage> frames(int index)
{
    std::vector<CompressedImage> out;
    McapReplay                   reader(autoware_test::kFixture, hypha::Hz(10.0));
    for (const auto& frame : reader.read<CompressedImage>(topicOf(index, "raw_image/compressed"))) {
        out.push_back(frame.message);
    }
    return out;
}

// A process reads one parameter file: each stage makes its node, and ends it, before the next one is made.
std::vector<Image> decompress(const std::string& name, const std::vector<CompressedImage>& compressed)
{
    hypha::testing::Bus session("autoware_replay_decompress_" + name, autoware_test::config("camera_" + name + "_decompressor.toml"));
    autoware_image_transport_decompressor::ImageTransportDecompressorNode node;
    StepHarness                                                           harness(node);
    std::vector<Image>                                                    out;
    int64_t                                                               at = 1'656'075'306'000'000'000LL;
    for (const CompressedImage& frame : compressed) {
        harness.deliver(node.input, std::vector<CompressedImage>{frame}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 5'000'000));
        for (const Image& image : harness.sent(node.output)) {
            out.push_back(image);
        }
        at += 100'000'000;
    }
    return out;
}

std::vector<Image> rectify(const std::string& name, int index, const std::vector<Image>& raw)
{
    McapReplay                    reader(autoware_test::kFixture, hypha::Hz(10.0));
    hypha::testing::Bus                   session("autoware_replay_rectify_" + name, autoware_test::config("camera_" + name + "_rectify.toml"));
    image_proc_nodes::RectifyNode node;
    StepHarness                   harness(node);
    harness.deliver(node.camera_info, reader.read<CameraInfo>(topicOf(index, "camera_info")).front().message, hypha::Time::fromNanos(0));
    std::vector<Image> out;
    int64_t            at = 1'656'075'306'000'000'000LL;
    for (const Image& image : raw) {
        harness.deliver(node.image, std::vector<Image>{image}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 10'000'000));
        for (const Image& rect : harness.sent(node.image_rect)) {
            out.push_back(rect);
        }
        at += 100'000'000;
    }
    return out;
}

std::vector<Objects> detect(const std::string& name, const std::vector<Image>& rectified)
{
    // the detector loads its model and labels where the launch runs it, in systems/autoware: their paths are relative to it
    const std::filesystem::path before = std::filesystem::current_path();
    std::filesystem::current_path(std::filesystem::path(AUTOWARE_CONFIG_DIR).parent_path());
    hypha::testing::Bus               session("autoware_replay_yolox_" + name, autoware_test::config("camera_" + name + "_yolox.toml"));
    autoware_yolox::YoloXNode node;
    std::filesystem::current_path(before);
    StepHarness          harness(node);
    std::vector<Objects> out;
    int64_t              at = 1'656'075'306'000'000'000LL;
    for (const Image& image : rectified) {
        harness.deliver(node.image, std::vector<Image>{image}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 20'000'000));
        for (const Objects& rois : harness.sent(node.objects)) {
            out.push_back(rois);
        }
        at += 100'000'000;
    }
    return out;
}

/// The ROIs of the frames of camera @p index (named @p name), one message for each frame.
std::vector<Objects> detections(int index, const std::string& name)
{
    return detect(name, rectify(name, index, decompress(name, frames(index))));
}

double seconds(const std_msgs::Header& header)
{
    return static_cast<double>(header.stamp.secs) + static_cast<double>(header.stamp.nsecs) * 1e-9;
}

/// The clusters of the lidar fused with the ROIs of the three cameras: the ROIs of each camera are delivered with the first cluster message
/// that is not older than them, then a step 300 ms later lets a group that still waits go with the timeout.
std::vector<Objects> fuse(const std::vector<Objects>& clusters)
{
    const std::array<std::pair<int, std::string>, 3> cameras = {{{0, "top"}, {1, "left"}, {2, "right"}}};
    McapReplay                                       reader(autoware_test::kFixture, hypha::Hz(10.0));
    std::vector<std::vector<Objects>>                rois;
    for (const auto& [index, name] : cameras) {
        rois.push_back(detections(index, name));
    }
    hypha::testing::Bus                                      session("autoware_replay_fusion", autoware_test::config("roi_cluster_fusion.toml"));
    autoware_image_projection_based_fusion::RoiClusterFusionNode node;
    StepHarness                                                  harness(node);

    std::vector<geometry_msgs::TransformStamped> fixed;
    for (const auto& item : reader.read<tf2_msgs::TFMessage>("/tf_static")) {
        fixed.insert(fixed.end(), item.message.transforms.begin(), item.message.transforms.end());
    }
    hypha::testing::deliverStatic(harness, node.transforms, fixed);

    auto camera_node = node.cameras().begin();
    for (const auto& [index, name] : cameras) {
        static_cast<void>(name);
        harness.deliver(camera_node->camera_info, reader.read<CameraInfo>(topicOf(index, "camera_info")).front().message,
                        hypha::Time::fromNanos(0));
        ++camera_node;
    }

    std::vector<Objects> out;
    std::vector<size_t>  next(cameras.size(), 0);
    int64_t              at = 1'656'075'306'000'000'000LL;
    const auto           collect = [&] {
        for (const Objects& result : harness.sent(node.output)) {
            out.push_back(result);
        }
    };
    for (const Objects& message : clusters) {
        harness.deliver(node.clusters, std::vector<Objects>{message}, hypha::Time::fromNanos(at));
        camera_node = node.cameras().begin();
        for (size_t c = 0; c < cameras.size(); ++c, ++camera_node) {
            std::vector<Objects> due;
            while (next[c] < rois[c].size() && seconds(rois[c][next[c]].header) <= seconds(message.header) + 0.05) {
                due.push_back(rois[c][next[c]++]);
            }
            if (!due.empty()) {
                harness.deliver(camera_node->rois, due, hypha::Time::fromNanos(at));
            }
        }
        harness.step(node, stepAt(at + 20'000'000));
        collect();
        at += 100'000'000;
    }
    harness.step(node, stepAt(at + 400'000'000));
    collect();
    return out;
}

}  // namespace camera

using autoware_perception_msgs::ObjectClassification;

// The cameras of the Isuzu bags look at a park (grass, trees, a path: bags 1 and 4, all three cameras), where no YOLOX class is: the detector finds no
// ROI in the frames of the slice, so the fusion has nothing to label with and drops every cluster, as upstream's remove_unknown does. That is what the
// slice's own scene gives; the labelling is checked on a street below.
TEST(AutowarePerceptionReplay, TheParkOfTheSliceHasNoRoisSoNoClusterIsLabelled)
{
    const Chain chain = runChain();
    const auto  fused = camera::fuse(chain.objects);
    ASSERT_EQ(fused.size(), chain.objects.size());
    size_t total = 0;
    for (size_t i = 0; i < fused.size(); ++i) {
        total += chain.objects[i].feature_objects.size();
        EXPECT_EQ(fused[i].header.stamp.nsecs, chain.objects[i].header.stamp.nsecs);
        EXPECT_TRUE(fused[i].feature_objects.empty()) << "cloud " << i;
    }
    EXPECT_GT(total, 100U);
    for (const auto& [index, name] : std::array<std::pair<int, const char*>, 3>{{{0, "top"}, {1, "left"}, {2, "right"}}}) {
        for (const Objects& rois : camera::detections(index, name)) {
            EXPECT_TRUE(rois.feature_objects.empty()) << name;
        }
    }
}

// A street (the test image of the detector's port: two trucks, a car and a pedestrian): the real weights find the white truck, a cluster of a lidar
// that is behind its ROI (made here: the ROI's centre ray at 12 m, a box of points of a truck's size, in base_link through a camera that looks
// along x) is labelled TRUCK by the fusion, and the shape estimation fits a bounding box to it. The cluster that is beside the truck, where no
// ROI is, is dropped.
TEST(AutowarePerceptionReplay, ADetectedTruckOfAStreetLabelsTheClusterBehindItAndTheBoxFollows)
{
    const cv::Mat bgr = cv::imread(AUTOWARE_STREET_IMAGE, cv::IMREAD_COLOR);
    ASSERT_FALSE(bgr.empty()) << AUTOWARE_STREET_IMAGE;

    camera::Image image;
    image.header.frame_id = "camera_top/camera_optical_link";
    image.header.stamp.secs = 1656075306;
    image.height = static_cast<uint32_t>(bgr.rows);
    image.width = static_cast<uint32_t>(bgr.cols);
    image.encoding = "bgr8";
    image.step = static_cast<uint32_t>(bgr.cols * 3);
    image.data.assign(bgr.data, bgr.data + bgr.total() * 3);
    const std::vector<Objects> detected = camera::detect("top", {image});
    ASSERT_EQ(detected.size(), 1U);

    // the strongest truck of the picture
    const tier4_perception_msgs::DetectedObjectWithFeature* truck = nullptr;
    for (const auto& object : detected.front().feature_objects) {
        if (object.object.classification.front().label == ObjectClassification::TRUCK
            && (truck == nullptr || object.object.existence_probability > truck->object.existence_probability)) {
            truck = &object;
        }
    }
    ASSERT_NE(truck, nullptr);

    // a pinhole camera of the size of the picture; a cluster of 5 x 5 points that projects to the truck's ROI, 12 m ahead
    camera::CameraInfo info;
    info.width = image.width;
    info.height = image.height;
    info.distortion_model = "plumb_bob";
    info.D.assign(5, 0.0);
    const double f = 800.0, cx = 0.5 * image.width, cy = 0.5 * image.height;
    info.K = {f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0};
    info.R = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.P = {f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
    const auto& roi = truck->feature.roi;
    const double depth = 12.0;
    const auto   clusterOf = [&](double u0, double v0, double u1, double v1) {
        tier4_perception_msgs::DetectedObjectWithFeature object;
        object.object.classification.emplace_back();
        object.object.classification.back().probability = 1.0F;
        sensor_msgs::PointCloud2Modifier modifier(object.feature.cluster);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(25);
        sensor_msgs::PointCloud2Iterator<float> x(object.feature.cluster, "x"), y(object.feature.cluster, "y"), z(object.feature.cluster, "z");
        for (int i = 0; i < 5; ++i) {
            for (int j = 0; j < 5; ++j, ++x, ++y, ++z) {
                const double u = u0 + (u1 - u0) * i / 4.0, v = v0 + (v1 - v0) * j / 4.0;
                // the pixel's ray at `depth`, optical (right, down, forward) to base_link (forward, left, up)
                *x = static_cast<float>(depth);
                *y = static_cast<float>(-(u - cx) * depth / f);
                *z = static_cast<float>(-(v - cy) * depth / f);
            }
        }
        object.object.kinematics.pose_with_covariance.pose.position.x = depth;
        return object;
    };
    Objects clusters;
    clusters.header.frame_id = "base_link";
    clusters.header.stamp = image.header.stamp;
    clusters.feature_objects.push_back(clusterOf(roi.x_offset, roi.y_offset, roi.x_offset + roi.width, roi.y_offset + roi.height));
    // beside the truck: the same size, on the other side of the picture
    const double shift = roi.x_offset < image.width / 2 ? 0.5 * image.width : -0.5 * image.width;
    clusters.feature_objects.push_back(
        clusterOf(roi.x_offset + shift, roi.y_offset, roi.x_offset + roi.width + shift, roi.y_offset + roi.height));

    std::vector<Objects> fused;
    {   // a process reads one parameter file: the fusion ends before the shape estimation starts
    hypha::testing::Bus                                                  session("autoware_replay_street", autoware_test::config("roi_cluster_fusion.toml"));
    autoware_image_projection_based_fusion::RoiClusterFusionNode node;
    StepHarness                                                  harness(node);
    geometry_msgs::TransformStamped                              optical;
    optical.header.frame_id = "base_link";
    optical.child_frame_id = "camera_top/camera_optical_link";
    optical.transform.rotation.x = -0.5;
    optical.transform.rotation.y = 0.5;
    optical.transform.rotation.z = -0.5;
    optical.transform.rotation.w = 0.5;
    hypha::testing::deliverStatic(harness, node.transforms, {optical});
    harness.deliver(node.cameras().front().camera_info, info, hypha::Time::fromNanos(0));
    int64_t at = 1'656'075'306'000'000'000LL;
    harness.deliver(node.clusters, std::vector<Objects>{clusters}, hypha::Time::fromNanos(at));
    harness.deliver(node.cameras().front().rois, std::vector<Objects>{detected.front()}, hypha::Time::fromNanos(at));
    harness.step(node, stepAt(at + 20'000'000));
    harness.step(node, stepAt(at + 400'000'000));   // the other cameras have no ROIs: the group goes with the timeout
    fused = harness.sent(node.output);
    }
    ASSERT_EQ(fused.size(), 1U);
    ASSERT_EQ(fused.front().feature_objects.size(), 1U);
    EXPECT_EQ(fused.front().feature_objects.front().object.classification.front().label, ObjectClassification::TRUCK);

    const auto shaped = estimate(fused);
    ASSERT_EQ(shaped.size(), 1U);
    ASSERT_EQ(shaped.front().feature_objects.size(), 1U);
    const auto& object = shaped.front().feature_objects.front().object;
    EXPECT_EQ(object.classification.front().label, ObjectClassification::TRUCK);
    EXPECT_EQ(object.shape.type, autoware_perception_msgs::Shape::BOUNDING_BOX);
}
