// The step without a bus: hypha::testing::StepHarness runs VoxelGridDownsampleNode::step() on
// the clouds the test delivers. The parameter file is this test's (autoware_voxel_downsample_test.toml).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware_voxel_downsample/voxel_grid_downsample_node.h"
#include "voxel_fixtures.h"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <type_traits>
#include <vector>

namespace {

using hypha::Time;
using autoware_voxel_downsample::VoxelGridDownsampleNode;
using PointCloud2 = VoxelGridDownsampleNode::PointCloud2;
using voxel_fixtures::filterDirectly;
using voxel_fixtures::makeCloud;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;      // 20 s
constexpr int64_t kSilenceLimit = 1000 * kMilli;  // silence_ms of the input (the TOML of this test)

// The ROS 2 name of the upstream core and the SDK's name of the type are one type: a cloud goes
// from the node to the core without a copy of another type.
static_assert(std::is_same_v<sensor_msgs::msg::PointCloud2, sensor_msgs::PointCloud2>);

/// The CycleTime of a step at @p nanos.
hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

class VoxelDownsampleStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(VOXEL_DOWNSAMPLE_TEST_CONFIG);
        this->node = std::make_unique<VoxelGridDownsampleNode>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
    }

    /// Runs one step at @p nanos and returns what it sent.
    std::vector<PointCloud2> stepOnce(int64_t nanos)
    {
        this->harness->step(*this->node, stepAt(nanos));
        return this->harness->sent(this->node->output);
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<VoxelGridDownsampleNode>     node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

TEST_F(VoxelDownsampleStep, AUsableCloudIsSentAsTheCoreFiltersIt)
{
    const PointCloud2 cloud = makeCloud({{0.1F, 0.1F, 0.1F, 100.0F}, {0.2F, 0.2F, 0.2F, 100.0F},
                                         {0.9F, 0.9F, 0.9F, 100.0F}, {3.0F, 0.1F, 0.1F, 50.0F}});
    this->harness->deliver(this->node->input, std::vector<PointCloud2>{cloud}, Time::fromNanos(kStart));
    const std::vector<PointCloud2> sent = this->stepOnce(kStart + 10 * kMilli);

    ASSERT_EQ(sent.size(), 1U);
    const auto expected = filterDirectly(cloud);
    ASSERT_TRUE(expected.has_value()) << expected.error();
    EXPECT_EQ(sent.front().data, expected->data);
    EXPECT_EQ(sent.front().width, expected->width);
    EXPECT_EQ(sent.front().row_step, expected->row_step);
    // The output keeps the input's stamp and frame (upstream sets them in the core).
    EXPECT_EQ(sent.front().header.stamp.secs, cloud.header.stamp.secs);
    EXPECT_EQ(sent.front().header.frame_id, "sensor_frame");
}

TEST_F(VoxelDownsampleStep, AnEmptyCloudIsFilteredAsTheCoreFiltersIt)
{
    const PointCloud2 cloud = makeCloud({});
    this->harness->deliver(this->node->input, std::vector<PointCloud2>{cloud}, Time::fromNanos(kStart));
    const std::vector<PointCloud2> sent = this->stepOnce(kStart + 10 * kMilli);

    const auto expected = filterDirectly(cloud);
    ASSERT_TRUE(expected.has_value()) << expected.error();
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent.front().width, 0U);
    EXPECT_EQ(sent.front().data, expected->data);
}

TEST_F(VoxelDownsampleStep, TheFieldsAreKeptAndTheValuesOfTheFieldsTheFilterDoesNotWriteAreZero)
{
    const PointCloud2 cloud = makeCloud({{0.1F, 0.1F, 0.1F, 10.0F}, {0.2F, 0.2F, 0.2F, 30.0F}});
    this->harness->deliver(this->node->input, std::vector<PointCloud2>{cloud}, Time::fromNanos(kStart));
    const std::vector<PointCloud2> sent = this->stepOnce(kStart + 10 * kMilli);

    ASSERT_EQ(sent.size(), 1U);
    const PointCloud2& out = sent.front();
    // The six fields are kept as they are (the upstream output copies them).
    EXPECT_EQ(out.fields.size(), 6U);
    EXPECT_EQ(out.point_step, 16U);
    // return_type and channel are not written by the filter: the centroid carries x, y, z and
    // intensity only, so these two fields of every output point are zero.
    sensor_msgs::PointCloud2ConstIterator<uint8_t>  return_type(out, "return_type");
    sensor_msgs::PointCloud2ConstIterator<uint16_t> channel(out, "channel");
    for (; return_type != return_type.end(); ++return_type, ++channel) {
        EXPECT_EQ(*return_type, 0U);
        EXPECT_EQ(*channel, 0U);
    }
}

TEST_F(VoxelDownsampleStep, ACloudWithoutIntensitySendsNothing)
{
    PointCloud2 cloud = makeCloud({{0.1F, 0.1F, 0.1F, 10.0F}});
    for (auto& field : cloud.fields) {
        if (field.name == "intensity") {
            field.name = "reflectance";
        }
    }
    this->harness->deliver(this->node->input, std::vector<PointCloud2>{cloud}, Time::fromNanos(kStart));
    EXPECT_TRUE(this->stepOnce(kStart + 10 * kMilli).empty());
}

TEST_F(VoxelDownsampleStep, ACloudWhoseDataDoesNotMatchItsSizeSendsNothing)
{
    PointCloud2 cloud = makeCloud({{0.1F, 0.1F, 0.1F, 10.0F}});
    cloud.data.pop_back();
    this->harness->deliver(this->node->input, std::vector<PointCloud2>{cloud}, Time::fromNanos(kStart));
    EXPECT_TRUE(this->stepOnce(kStart + 10 * kMilli).empty());
}

TEST_F(VoxelDownsampleStep, AUsableCloudAtTheLimitIsSentAndOneAfterItIsNot)
{
    const PointCloud2 cloud = makeCloud({{0.1F, 0.1F, 0.1F, 10.0F}});
    this->harness->deliver(this->node->input, std::vector<PointCloud2>{cloud}, Time::fromNanos(kStart));
    EXPECT_EQ(this->stepOnce(kStart + kSilenceLimit).size(), 1U);  // at the limit: usable
    EXPECT_TRUE(this->stepOnce(kStart + kSilenceLimit + 1).empty());
    EXPECT_EQ(this->node->input.verdict(), hypha::InputVerdict::Stale);
}

TEST_F(VoxelDownsampleStep, AnInputThatNeverArrivedSendsNothing)
{
    this->harness->setNeverArrived(this->node->input);
    EXPECT_TRUE(this->stepOnce(kStart).empty());
    EXPECT_EQ(this->node->input.verdict(), hypha::InputVerdict::NeverArrived);
}
