// The started cycle on the bus: the test is the publisher of the three lidars and the subscriber of the output. Simulated time, so
// the run is deterministic. The clouds that wait for the others of their group are held across steps: the SDK copies a view that a
// step keeps (hypha/view.h), and the group that comes out has all three.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "autoware_concatenate_and_time_sync/concatenate_and_time_sync_node.h"
#include "concatenate_fixtures.h"

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

using autoware_concatenate_and_time_sync::ConcatenateAndTimeSyncNode;
using concatenate_fixtures::makeCloud;
using concatenate_fixtures::pointsOf;
using concatenate_fixtures::Points;
using hypha::Time;
using PointCloud2 = ConcatenateAndTimeSyncNode::PointCloud2;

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

/// Runs @p node for @p milliseconds of real time, so a cloud that was sent reaches it.
bool runFor(hypha::testing::Bus& node, int milliseconds)
{
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
    while (std::chrono::steady_clock::now() < end) {
        if (!node.runFor(hypha::Duration::fromMillis(1)).ok()) {
            return false;
        }
    }
    return true;
}

}  // namespace

TEST(ConcatenateBus, TheCloudsOfTheThreeInputsComeOutAsOneCloud)
{
    // A domain of its own under the test root: the test never meets a system that runs on this host.
    const std::string domain = "t_" + std::to_string(::getpid()) + "_concat";
    ASSERT_EQ(::setenv("HYPHA_DOMAIN", domain.c_str(), 1), 0);
    ASSERT_TRUE(hypha::enableSimTime(Time::fromNanos(kStart)));

    std::vector<PointCloud2> received;
    {
        hypha::testing::Bus                node("concatenate_test", CONCATENATE_TEST_CONFIG);
        ConcatenateAndTimeSyncNode cycle;
        cycle.setup();  // the triggers, as runNode calls it before the start
        const std::expected<void, std::string> started = cycle.start();
        ASSERT_TRUE(started.has_value()) << started.error();

        hypha::testing::Bus                       sensors;
        hypha::testing::Publisher<PointCloud2>     right = sensors.advertise<PointCloud2>(hypha::Topic{"/concatenate_test/right"});
        hypha::testing::Publisher<PointCloud2>     top = sensors.advertise<PointCloud2>(hypha::Topic{"/concatenate_test/top"});
        hypha::testing::Publisher<PointCloud2>     left = sensors.advertise<PointCloud2>(hypha::Topic{"/concatenate_test/left"});
        hypha::testing::Subscriber<PointCloud2>    output = sensors.subscribe<PointCloud2>(hypha::Topic{"/concatenate_test/output"}, CollectClouds{&received});

        // each cloud is run before the next one is sent: the first two wait for the third, in a step of their own
        ASSERT_TRUE(right.publish(makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 100.0)));
        ASSERT_TRUE(runFor(node, 50));
        ASSERT_TRUE(top.publish(makeCloud({{2.0F, 0.0F, 0.0F}, {2.5F, 0.0F, 0.0F}}, "base_link", 100.0)));
        ASSERT_TRUE(runFor(node, 50));
        EXPECT_TRUE(received.empty());
        ASSERT_TRUE(left.publish(makeCloud({{3.0F, 0.0F, 0.0F}}, "base_link", 100.0)));
        ASSERT_TRUE(runUntilCount(node, received, 1));

        EXPECT_EQ(output.missingSequences(), 0U);
    }
    ASSERT_TRUE(hypha::disableSimTime());

    ASSERT_EQ(received.size(), 1U);
    EXPECT_EQ(received[0].header.frame_id, "base_link");
    auto points = pointsOf(received[0]);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (Points{{1.0F, 0.0F, 0.0F}, {2.0F, 0.0F, 0.0F}, {2.5F, 0.0F, 0.0F}, {3.0F, 0.0F, 0.0F}}));
}

TEST(ConcatenateBus, AGroupThatWaitedTheTimeoutIsSentAtItsDeadlineWithoutAnotherCloud)
{
    const std::string domain = "t_" + std::to_string(::getpid()) + "_concat_timeout";
    ASSERT_EQ(::setenv("HYPHA_DOMAIN", domain.c_str(), 1), 0);
    ASSERT_TRUE(hypha::enableSimTime(Time::fromNanos(kStart)));

    std::vector<PointCloud2> received;
    {
        hypha::testing::Bus                node("concatenate_test", CONCATENATE_TEST_CONFIG);
        ConcatenateAndTimeSyncNode cycle;
        cycle.setup();
        const std::expected<void, std::string> started = cycle.start();
        ASSERT_TRUE(started.has_value()) << started.error();

        hypha::testing::Bus                    sensors;
        hypha::testing::Publisher<PointCloud2>  right = sensors.advertise<PointCloud2>(hypha::Topic{"/concatenate_test/right"});
        hypha::testing::Publisher<PointCloud2>  top = sensors.advertise<PointCloud2>(hypha::Topic{"/concatenate_test/top"});
        hypha::testing::Subscriber<PointCloud2> output = sensors.subscribe<PointCloud2>(hypha::Topic{"/concatenate_test/output"}, CollectClouds{&received});

        // the left lidar says nothing: the group has two clouds, and no other cloud comes to step the node
        ASSERT_TRUE(right.publish(makeCloud({{1.0F, 0.0F, 0.0F}}, "base_link", 100.0)));
        ASSERT_TRUE(runFor(node, 30));
        ASSERT_TRUE(top.publish(makeCloud({{2.0F, 0.0F, 0.0F}}, "base_link", 100.0)));
        ASSERT_TRUE(runFor(node, 30));
        EXPECT_TRUE(received.empty());

        // timeout_sec is 0.2 s of the clock, from the first cloud; the inputs' silence_ms is 2 s, so only the step's deadline
        // sends the group
        ASSERT_TRUE(hypha::advanceSimTime(hypha::Duration::fromMillis(300)));
        ASSERT_TRUE(runUntilCount(node, received, 1));
        EXPECT_EQ(output.missingSequences(), 0U);
    }
    ASSERT_TRUE(hypha::disableSimTime());

    ASSERT_EQ(received.size(), 1U);
    auto points = pointsOf(received[0]);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (Points{{1.0F, 0.0F, 0.0F}, {2.0F, 0.0F, 0.0F}}));
}
