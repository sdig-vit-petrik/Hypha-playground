#include <gtest/gtest.h>

#include "livox_hap/handover.h"

#include <string>
#include <thread>
#include <vector>

using livox_hap::Handover;

namespace {

// Two kinds of message: a number and a text.
using Queue = Handover<int, std::string>;

}  // namespace

TEST(Handover, PopReturnsMessagesInPushOrderWhateverTheirKind)
{
    Queue queue(4U);
    queue.push(1);
    queue.push(std::string("two"));
    queue.push(3);
    EXPECT_EQ(queue.tryPop(), Queue::Item{1});
    EXPECT_EQ(queue.tryPop(), Queue::Item{std::string("two")});
    EXPECT_EQ(queue.tryPop(), Queue::Item{3});
    EXPECT_EQ(queue.dropped(), 0U);
}

TEST(Handover, PushReportsWhetherItDroppedAMessage)
{
    Queue queue(1U);
    EXPECT_FALSE(queue.push(1));
    EXPECT_TRUE(queue.push(2));
}

TEST(Handover, KindAtItsDepthDropsItsOldestAndCountsIt)
{
    Queue queue(2U);
    queue.push(1);
    queue.push(2);
    queue.push(3);
    EXPECT_EQ(queue.dropped(), 1U);
    EXPECT_EQ(queue.tryPop(), Queue::Item{2});
    EXPECT_EQ(queue.tryPop(), Queue::Item{3});
}

TEST(Handover, ABurstOfPacketsLeavesTheImuSampleQueued)
{
    Queue queue(2U);
    queue.push(std::string("imu"));
    for (int packet = 0; packet < 100; ++packet) {
        queue.push(packet);
    }
    EXPECT_EQ(queue.dropped(), 98U);
    EXPECT_EQ(queue.tryPop(), Queue::Item{std::string("imu")});
    EXPECT_EQ(queue.tryPop(), Queue::Item{98});
    EXPECT_EQ(queue.tryPop(), Queue::Item{99});
}

TEST(Handover, TryPopOfAnEmptyQueueReturnsEmptyAtOnce)
{
    Queue queue(2U);
    EXPECT_EQ(queue.tryPop(), std::nullopt);
    queue.push(7);
    EXPECT_EQ(queue.pending(), 1U);
    EXPECT_EQ(queue.tryPop(), Queue::Item{7});
    EXPECT_EQ(queue.tryPop(), std::nullopt);
    EXPECT_EQ(queue.pending(), 0U);
}

TEST(Handover, MessagesPushedFromAnotherThreadArriveInOrder)
{
    constexpr int    kCount = 100;
    Queue            queue(static_cast<std::size_t>(kCount));
    std::vector<int> received;

    std::thread sdkThread([&queue] {
        for (int i = 0; i < kCount; ++i) {
            queue.push(i);
        }
    });
    sdkThread.join();
    for (std::optional<Queue::Item> item = queue.tryPop(); item.has_value(); item = queue.tryPop()) {
        received.push_back(std::get<int>(*item));
    }

    ASSERT_EQ(received.size(), static_cast<std::size_t>(kCount));
    for (int i = 0; i < kCount; ++i) {
        EXPECT_EQ(received[static_cast<std::size_t>(i)], i);
    }
    EXPECT_EQ(queue.dropped(), 0U);
}

TEST(Handover, ZeroDepthIsRefused)
{
    EXPECT_THROW(Queue(0U), std::invalid_argument);
}
