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
    EXPECT_EQ(queue.pop(), Queue::Item{1});
    EXPECT_EQ(queue.pop(), Queue::Item{std::string("two")});
    EXPECT_EQ(queue.pop(), Queue::Item{3});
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
    EXPECT_EQ(queue.pop(), Queue::Item{2});
    EXPECT_EQ(queue.pop(), Queue::Item{3});
}

TEST(Handover, ABurstOfPacketsLeavesTheImuSampleQueued)
{
    Queue queue(2U);
    queue.push(std::string("imu"));
    for (int packet = 0; packet < 100; ++packet) {
        queue.push(packet);
    }
    EXPECT_EQ(queue.dropped(), 98U);
    EXPECT_EQ(queue.pop(), Queue::Item{std::string("imu")});
    EXPECT_EQ(queue.pop(), Queue::Item{98});
    EXPECT_EQ(queue.pop(), Queue::Item{99});
}

TEST(Handover, StopLetsTheWorkerDrainThenEnds)
{
    Queue queue(2U);
    queue.push(7);
    queue.stop();
    EXPECT_EQ(queue.pop(), Queue::Item{7});
    EXPECT_EQ(queue.pop(), std::nullopt);
}

TEST(Handover, StopWakesAWorkerWaitingOnAnEmptyQueue)
{
    Queue                      queue(2U);
    std::optional<Queue::Item> result = 0;
    std::thread                worker([&queue, &result] { result = queue.pop(); });
    queue.stop();
    worker.join();
    EXPECT_EQ(result, std::nullopt);
}

TEST(Handover, MessagesPushedFromAnotherThreadArriveInOrder)
{
    constexpr int    kCount = 100;
    Queue            queue(static_cast<std::size_t>(kCount));
    std::vector<int> received;

    std::thread worker([&queue, &received] {
        for (std::optional<Queue::Item> item = queue.pop(); item.has_value(); item = queue.pop()) {
            received.push_back(std::get<int>(*item));
        }
    });
    std::thread sdkThread([&queue] {
        for (int i = 0; i < kCount; ++i) {
            queue.push(i);
        }
        queue.stop();
    });
    sdkThread.join();
    worker.join();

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
