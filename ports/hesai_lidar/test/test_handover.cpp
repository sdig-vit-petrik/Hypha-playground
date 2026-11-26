#include <gtest/gtest.h>

#include "hesai_lidar/handover.h"

#include <chrono>
#include <string>
#include <thread>
#include <vector>

using hesai_lidar::Handover;
using std::chrono::milliseconds;

namespace {

// Two kinds of message: a number and a text.
using Queue = Handover<int, std::string>;

constexpr milliseconds kShort{20};
constexpr milliseconds kLong{5000};

}  // namespace

TEST(Handover, PopReturnsMessagesInPushOrderWhateverTheirKind)
{
    Queue queue(4U);
    queue.push(1);
    queue.push(std::string("two"));
    queue.push(3);
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{1});
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{std::string("two")});
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{3});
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
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{2});
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{3});
}

TEST(Handover, ABurstOfOneKindLeavesTheOtherKindQueued)
{
    Queue queue(2U);
    queue.push(std::string("cloud"));
    for (int sample = 0; sample < 100; ++sample) {
        queue.push(sample);
    }
    EXPECT_EQ(queue.dropped(), 98U);
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{std::string("cloud")});
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{98});
    EXPECT_EQ(queue.popFor(kShort), Queue::Item{99});
}

TEST(Handover, PopTimesOutOnAnEmptyQueue)
{
    Queue queue(2U);
    EXPECT_EQ(queue.popFor(kShort), std::nullopt);
    EXPECT_FALSE(queue.stopped());
}

TEST(Handover, StopLetsTheWorkerDrainThenEnds)
{
    Queue queue(2U);
    queue.push(7);
    queue.stop();
    EXPECT_TRUE(queue.stopped());
    EXPECT_EQ(queue.popFor(kLong), Queue::Item{7});
    EXPECT_EQ(queue.popFor(kLong), std::nullopt);
}

TEST(Handover, StopWakesAWorkerWaitingOnAnEmptyQueue)
{
    Queue                      queue(2U);
    std::optional<Queue::Item> result = 0;
    std::thread                worker([&queue, &result] { result = queue.popFor(kLong); });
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
        for (std::optional<Queue::Item> item = queue.popFor(kLong); item.has_value();
             item = queue.popFor(kLong)) {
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
