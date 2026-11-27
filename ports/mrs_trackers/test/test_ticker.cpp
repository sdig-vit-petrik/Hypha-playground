// The Ticker: the timer of a plugin that has no thread.

#include <mrs_uav_managers/ticker.h>

#include <gtest/gtest.h>

namespace {

using mrs_uav_managers::Ticker;

hypha::Time at(int64_t millis) {
  return hypha::Time::fromNanos(millis * 1'000'000);
}

TEST(Ticker, TheFirstPollAnchorsTheGridAndGivesNoTick) {

  Ticker ticker(hypha::Duration::fromMillis(10));

  EXPECT_EQ(ticker.poll(at(1000)), 0U);
  EXPECT_EQ(ticker.poll(at(1009)), 0U);
  EXPECT_EQ(ticker.poll(at(1010)), 1U);
}

TEST(Ticker, OneTickForEveryStepOfTheSamePeriod) {

  Ticker ticker(hypha::Duration::fromMillis(10));

  ticker.poll(at(0));
  for (int64_t t = 10; t <= 1000; t += 10) {
    ASSERT_EQ(ticker.poll(at(t)), 1U) << t;
  }
}

TEST(Ticker, ALateStepFindsEveryTickItMissedAndTheGridDoesNotDrift) {

  Ticker ticker(hypha::Duration::fromMillis(10));

  ticker.poll(at(0));
  EXPECT_EQ(ticker.poll(at(35)), 3U);   // 10, 20, 30
  EXPECT_EQ(ticker.poll(at(39)), 0U);
  EXPECT_EQ(ticker.poll(at(40)), 1U);   // 40: the grid is still on multiples of 10
}

TEST(Ticker, AnEarlyStepFindsNoneAndTheNextOneBothTicks) {

  Ticker ticker(hypha::Duration::fromMillis(10));

  ticker.poll(at(0));
  EXPECT_EQ(ticker.poll(at(10)), 1U);
  EXPECT_EQ(ticker.poll(at(19)), 0U);
  EXPECT_EQ(ticker.poll(at(30)), 2U);
}

TEST(Ticker, ASlowerRateTicksOnEveryNthStep) {

  Ticker ticker(hypha::Duration::fromMillis(100));

  ticker.poll(at(0));
  int ticks = 0;
  for (int64_t t = 10; t <= 1000; t += 10) {
    ticks += static_cast<int>(ticker.poll(at(t)));
  }
  EXPECT_EQ(ticks, 10);
}

TEST(Ticker, ARefusesAPeriodOfNothing) {

  EXPECT_THROW(Ticker(hypha::Duration::fromNanos(0)), std::invalid_argument);
  EXPECT_THROW(Ticker(hypha::Duration::fromNanos(-1)), std::invalid_argument);
}

}  // namespace
