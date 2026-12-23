// What the nodes of the stack make of the messages: the GNSS poser with the parameter file and the map origin of the stack, and the ground filter.

#include "rig.h"

#include "autoware_gnss_poser/gnss_poser_node.h"
#include "autoware_ground_filter/ground_filter_node.h"
#include "sanity_check.hpp"

#include <autoware/map_projection_loader/map_projection_loader.hpp>
#include <hypha/message_size.h>
#include <hypha/tf/testing.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

namespace {

/// What the simulator sent in one step.
struct Sent
{
    int64_t                                         elapsed_ns;
    autoware_sensing_msgs::GnssInsOrientationStamped orientation;
    sensor_msgs::NavSatFix                          fix;
    nav_msgs::Odometry                              truth;
    std::vector<sensor_msgs::PointCloud2>           clouds;
};

struct Drive
{
    /// A lap in steps of @p interval_ns, each at a cloud. One process has one parameter file at a time, so the simulator is gone before a node of
    /// the stack is made.
    explicit Drive(const std::string& file, int64_t interval_ns)
    {
        Rig rig(file);
        for (int64_t t = 0; t < rig.node.scene().route().lapNs(); t += interval_ns) {
            rig.step(t);
            if (t == 0) {
                tree = rig.harness.sent(rig.node.tf_static).at(0);
            }
            steps.push_back({t, rig.harness.sent(rig.node.autoware_orientation).at(0), rig.harness.sent(rig.node.fix).at(0),
                             rig.harness.sent(rig.node.truth_odometry).at(0), rig.harness.sent(rig.node.cloud)});
        }
    }

    tf2_msgs::TFMessage tree;
    std::vector<Sent>   steps;
};

hypha::CycleTime timeOf(int64_t elapsed_ns)
{
    hypha::CycleTime time;
    time.now = hypha::Time::fromNanos(kStart + elapsed_ns);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

/// The points of a cloud on the ground, and those within 30 m on what stands there, between knee height and the height at which the filter cuts.
struct Points
{
    size_t ground{0};
    size_t standing{0};
};

Points pointsOf(const sensor_msgs::PointCloud2& cloud)
{
    using soak_simulator::Lidar;
    using soak_simulator::LidarPoint;
    Points points;
    for (size_t i = 0; i < cloud.data.size() / sizeof(LidarPoint); ++i) {
        LidarPoint point;
        std::memcpy(&point, cloud.data.data() + i * sizeof(point), sizeof(point));
        if (point.intensity == Lidar::GROUND_INTENSITY) {
            ++points.ground;
        } else if (point.z > 0.5F && point.z < 2.0F && std::hypot(point.x, point.y) < 30.0F) {
            ++points.standing;
        }
    }
    return points;
}

class Stack : public testing::TestWithParam<const char*>
{
};

INSTANTIATE_TEST_SUITE_P(BothScenes, Stack, testing::Values(SOAK_SIMULATOR_CONFIG, SOAK_SIMULATOR_CITY),
                         [](const auto& info) { return std::string(info.index == 0 ? "OpenRoad" : "City"); });

}  // namespace

TEST_P(Stack, TheGnssPoserFindsTheTruth)
{
    const Drive drive(GetParam(), 1'300 * kMilli);

    const hypha::ConfigContext         configuration(std::string(AUTOWARE_CONFIG) + "/gnss_poser.toml");
    autoware_gnss_poser::GnssPoserNode poser;
    hypha::testing::StepHarness        harness(poser);
    harness.deliver(poser.map_projector_info,
                    autoware::map_projection_loader::load_info_from_yaml(std::string(AUTOWARE_CONFIG) + "/map_projector_info.yaml"),
                    hypha::Time::fromNanos(kStart));
    hypha::testing::deliverStatic(harness, poser.transforms, {drive.tree.transforms.begin(), drive.tree.transforms.end()});
    for (const Sent& sent : drive.steps) {
        const hypha::CycleTime time = timeOf(sent.elapsed_ns);
        harness.deliver(poser.autoware_orientation, sent.orientation, time.now);
        harness.deliver(poser.fix, std::vector{sent.fix}, time.now);
        harness.step(poser, time);
        const auto poses = harness.sent(poser.gnss_pose_cov);
        ASSERT_EQ(poses.size(), 1U) << "at " << sent.elapsed_ns;
        const auto& pose = poses[0].pose.pose;
        const auto& truth = sent.truth.pose.pose;
        // the noise of the fix, and of the orientation over the 2 m to the antenna: 2 cm and 2 mrad, never beyond 3.5 deviations
        EXPECT_EQ(poses[0].header.frame_id, sent.truth.header.frame_id);
        EXPECT_NEAR(pose.position.x, truth.position.x, 0.09);
        EXPECT_NEAR(pose.position.y, truth.position.y, 0.09);
        EXPECT_NEAR(pose.position.z, truth.position.z, 0.09);
        const double turned = 2.0 * std::acos(std::min(1.0, std::abs(pose.orientation.x * truth.orientation.x + pose.orientation.y * truth.orientation.y +
                                                                     pose.orientation.z * truth.orientation.z + pose.orientation.w * truth.orientation.w)));
        EXPECT_LT(turned, 0.013);
        EXPECT_NEAR(poses[0].pose.covariance[0], 0.02 * 0.02, 1e-9);
        EXPECT_NEAR(poses[0].pose.covariance[35], 0.002 * 0.002, 1e-9);
    }
}

TEST_P(Stack, TheGroundFilterTakesTheCloudAndLeavesWhatStandsOnTheGround)
{
    const Drive drive(GetParam(), 3 * kSecond);

    const hypha::ConfigContext              configuration(std::string(AUTOWARE_CONFIG) + "/ground_filter.toml");
    autoware_ground_filter::GroundFilterNode filter;
    hypha::testing::StepHarness             harness(filter);
    size_t                                  standing = 0;
    size_t                                  kept_standing = 0;
    for (const Sent& sent : drive.steps) {
        ASSERT_EQ(sent.clouds.size(), 1U);
        const sensor_msgs::PointCloud2& cloud = sent.clouds[0];
        EXPECT_TRUE(autoware::ground_filter::is_data_layout_compatible_with_point_xyzirc(cloud));
        EXPECT_EQ(cloud.data.size(), size_t{cloud.width} * cloud.height * cloud.point_step);
        EXPECT_EQ(cloud.row_step, cloud.width * cloud.point_step);
        EXPECT_GT(cloud.width, 20'000U);
        EXPECT_LT(hypha::serializedSize(cloud), 4'000'000U);  // cloud_max_bytes of the filters

        const hypha::CycleTime time = timeOf(sent.elapsed_ns);
        harness.deliver(filter.input, std::vector{cloud}, time.now);
        harness.step(filter, time);
        const auto kept = harness.sent(filter.output);
        ASSERT_EQ(kept.size(), 1U);

        const Points before = pointsOf(cloud);
        const Points after = pointsOf(kept[0]);
        EXPECT_LT(after.ground, before.ground / 100) << "at " << sent.elapsed_ns;
        standing += before.standing;
        kept_standing += after.standing;
    }
    // Not all: a point less than 10 degrees above the last ground that the filter saw before it is ground to it, as one seen over the roof of a
    // vehicle in front can be: 3 % of them on the open road, 10 % in the city.
    EXPECT_GT(standing, 10'000U);
    EXPECT_GT(kept_standing, standing * 85 / 100);
}
