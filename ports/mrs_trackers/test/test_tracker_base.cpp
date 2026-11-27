// The Ticker, the timer of a plugin that has no thread, and the entry of the Tracker base class that
// runs it: the loop of a plugin runs before its update, once for each period, also while it is inactive.

#include "tracker_rig.h"

#include <mrs_uav_managers/ticker.h>
#include <mrs_uav_managers/tracker.h>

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

// | ---------------------- the entry of the Tracker ---------------------- |

/// A tracker that records what the base class does with it: its loop and its update, in order.
class Probe : public mrs_uav_managers::Tracker {
public:
  Probe() = default;
  explicit Probe(hypha::Duration loop_period) : Tracker(loop_period) {
  }

  mrs_uav_managers::Result activate(const std::optional<mrs_msgs::TrackerCommand> &) override {
    return {true, ""};
  }
  void                    deactivate() override {
  }
  mrs_msgs::TrackerStatus getStatus() const override {
    return {};
  }

  std::string events;

protected:
  void onLoop() override {
    events += 'L';
  }

  std::optional<mrs_msgs::TrackerCommand> onUpdate(const mrs_msgs::UavState &, const mrs_uav_managers::ControlOutput &,
                                                   const mrs_uav_managers::StepContext &) override {
    events += 'U';
    return {};
  }
};

mrs_uav_managers::StepContext stepAt(int64_t millis) {
  return {rig::stepAt(millis * 1'000'000)};
}

TEST(TrackerBase, TheLoopRunsBeforeTheUpdateOnceForEachPeriodAndTheFirstCallOnlyAnchors) {

  Probe tracker(hypha::Duration::fromMillis(10));

  tracker.update({}, {}, stepAt(1000));
  tracker.update({}, {}, stepAt(1010));
  tracker.update({}, {}, stepAt(1035));  // late: the instants 1020 and 1030 have passed
  tracker.update({}, {}, stepAt(1036));

  EXPECT_EQ(tracker.events, "U" "LU" "LLU" "U");
}

TEST(TrackerBase, ATrackerWithoutALoopIsOnlyUpdated) {

  Probe tracker;

  for (int i = 0; i < 5; i++) {
    tracker.update({}, {}, stepAt(1000 + 10 * i));
  }

  EXPECT_EQ(tracker.events, "UUUUU");
}

TEST(TrackerBase, TheLoopRunsWhileTheTrackerIsNotActiveToo) {

  Probe tracker(hypha::Duration::fromMillis(10));

  tracker.update({}, {}, stepAt(1000));
  tracker.update({}, {}, stepAt(1010));
  ASSERT_FALSE(tracker.getStatus().active);

  EXPECT_EQ(tracker.events, "ULU");
}

TEST(TrackerBase, AStepWhoseTimeWentBackIsAProgrammingError) {

  Probe tracker(hypha::Duration::fromMillis(10));

  tracker.update({}, {}, stepAt(1000));

  EXPECT_THROW(tracker.update({}, {}, stepAt(999)), std::logic_error);
  EXPECT_NO_THROW(tracker.update({}, {}, stepAt(1000)));  // the same time again is a step
}

}  // namespace
