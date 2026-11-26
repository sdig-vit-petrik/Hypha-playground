#include <gtest/gtest.h>

#include "hesai_lidar/handover.h"

#include <thread>
#include <vector>

using hesai_lidar::Handover;

TEST(Handover, PopReturnsItemsInPushOrder)
{
    Handover<int> handover(4U);
    handover.push(1);
    handover.push(2);
    handover.push(3);
    EXPECT_EQ(handover.pop(), 1);
    EXPECT_EQ(handover.pop(), 2);
    EXPECT_EQ(handover.pop(), 3);
    EXPECT_EQ(handover.dropped(), 0U);
}

TEST(Handover, FullQueueDropsTheOldestItemAndCountsIt)
{
    Handover<int> handover(2U);
    handover.push(1);
    handover.push(2);
    handover.push(3);
    EXPECT_EQ(handover.dropped(), 1U);
    EXPECT_EQ(handover.pop(), 2);
    EXPECT_EQ(handover.pop(), 3);
}

TEST(Handover, StopLetsTheWorkerDrainThenEnds)
{
    Handover<int> handover(2U);
    handover.push(7);
    handover.stop();
    EXPECT_EQ(handover.pop(), 7);
    EXPECT_EQ(handover.pop(), std::nullopt);
}

TEST(Handover, StopWakesAWorkerWaitingOnAnEmptyQueue)
{
    Handover<int> handover(2U);
    std::optional<int> result = 0;
    std::thread worker([&handover, &result] { result = handover.pop(); });
    handover.stop();
    worker.join();
    EXPECT_EQ(result, std::nullopt);
}

TEST(Handover, ItemsPushedFromAnotherThreadArriveInOrder)
{
    constexpr int kCount = 100;
    Handover<int> handover(static_cast<std::size_t>(kCount));
    std::vector<int> received;

    std::thread worker([&handover, &received] {
        for (std::optional<int> item = handover.pop(); item.has_value(); item = handover.pop()) {
            received.push_back(*item);
        }
    });
    std::thread sdkThread([&handover] {
        for (int i = 0; i < kCount; ++i) {
            handover.push(i);
        }
        handover.stop();
    });
    sdkThread.join();
    worker.join();

    ASSERT_EQ(received.size(), static_cast<std::size_t>(kCount));
    for (int i = 0; i < kCount; ++i) {
        EXPECT_EQ(received[static_cast<std::size_t>(i)], i);
    }
    EXPECT_EQ(handover.dropped(), 0U);
}

TEST(Handover, ZeroDepthIsRefused)
{
    EXPECT_THROW(Handover<int>(0U), std::invalid_argument);
}
