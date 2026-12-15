// The started cycle on the bus: the test is the cloud publisher and the subscriber of the output.
// Simulated time, so the run is deterministic. Each cloud sent on the input comes out on the output,
// equal to the core's result for that cloud, with the input's stamp and frame.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "autoware_voxel_downsample/voxel_grid_downsample_node.h"
#include "voxel_fixtures.h"

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

using hypha::Time;
using autoware_voxel_downsample::VoxelGridDownsampleNode;
using PointCloud2 = VoxelGridDownsampleNode::PointCloud2;
using voxel_fixtures::filterDirectly;
using voxel_fixtures::makeCloud;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 100'000 * kMilli;  // T0

/// The subscriber callback: a named functor, as it outlives the call that registers it.
struct CollectClouds
{
    std::vector<PointCloud2>* received;

    void operator()(const hypha::testing::MessagePtr<PointCloud2>& message) const
    {
        this->received->push_back(*message);
    }
};

/// Runs @p node until @p count clouds have arrived; false after 20 s of real time or when a run fails.
bool runUntilCount(hypha::testing::Bus& node, const std::vector<PointCloud2>& received, size_t count)
{
    const auto giveUp = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (received.size() < count) {
        if (std::chrono::steady_clock::now() >= giveUp) {
            return false;
        }
        if (!node.runFor(hypha::Duration::fromMillis(1)).ok()) {
            return false;
        }
    }
    return true;
}

}  // namespace

TEST(VoxelDownsampleBus, EachCloudOfTheInputComesOutAsTheCoreFiltersIt)
{
    // A domain of its own under the test root: the test never meets a system that runs on this host.
    const std::string domain = "t_" + std::to_string(::getpid()) + "_voxel";
    ASSERT_EQ(::setenv("HYPHA_DOMAIN", domain.c_str(), 1), 0);
    ASSERT_TRUE(hypha::enableSimTime(Time::fromNanos(kStart)));

    const PointCloud2 first = makeCloud({{0.1F, 0.1F, 0.1F, 100.0F}, {0.2F, 0.2F, 0.2F, 100.0F},
                                         {0.9F, 0.9F, 0.9F, 100.0F}, {3.0F, 0.1F, 0.1F, 50.0F}});
    const PointCloud2 second = makeCloud({{1.1F, 1.1F, 1.1F, 90.0F}, {1.2F, 1.2F, 1.2F, 30.0F}});
    std::vector<PointCloud2> received;
    {
        hypha::testing::Bus                            node("voxel_downsample_test", VOXEL_DOWNSAMPLE_TEST_CONFIG);
        VoxelGridDownsampleNode                cycle;
        cycle.setup();  // the trigger, as runNode calls it before the start
        const std::expected<void, std::string> started = cycle.start();
        ASSERT_TRUE(started.has_value()) << started.error();

        hypha::testing::Publisher<PointCloud2> input = hypha::testing::Bus().advertise<PointCloud2>(
            hypha::Topic{"/voxel_downsample_test/input"});
        hypha::testing::Subscriber<PointCloud2> output = hypha::testing::Bus().subscribe<PointCloud2>(
            hypha::Topic{"/voxel_downsample_test/output"}, CollectClouds{&received});

        ASSERT_TRUE(input.publish(first));
        ASSERT_TRUE(runUntilCount(node, received, 1));
        ASSERT_TRUE(input.publish(second));
        ASSERT_TRUE(runUntilCount(node, received, 2));

        // No output was lost on the way to the subscriber.
        EXPECT_EQ(output.missingSequences(), 0U);
    }
    ASSERT_TRUE(hypha::disableSimTime());

    ASSERT_EQ(received.size(), 2U);
    const std::vector<PointCloud2> inputs = {first, second};
    for (size_t index = 0; index < inputs.size(); ++index) {
        const auto expected = filterDirectly(inputs[index]);
        ASSERT_TRUE(expected.has_value()) << expected.error();
        EXPECT_EQ(received[index].data, expected->data) << "cloud " << index;
        EXPECT_EQ(received[index].header.stamp.secs, inputs[index].header.stamp.secs) << "cloud " << index;
        EXPECT_EQ(received[index].header.frame_id, "sensor_frame") << "cloud " << index;
    }
}
