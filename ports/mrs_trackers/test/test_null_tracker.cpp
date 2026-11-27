// NullTracker: no command, ever, and the answers of upstream.

#include "tracker_rig.h"

#include <mrs_uav_managers/null_tracker.h>

#include <gtest/gtest.h>

namespace {

using mrs_uav_managers::NullTracker;

TEST(NullTracker, ItReturnsNoCommandWhetherItIsActiveOrNot) {

  NullTracker tracker;
  rig::Flight flight(tracker);

  for (int i = 0; i < 5; i++) {
    EXPECT_FALSE(flight.step().has_value());
  }

  ASSERT_TRUE(tracker.activate({}).success);

  for (int i = 0; i < 5; i++) {
    EXPECT_FALSE(flight.step().has_value());
  }
}

TEST(NullTracker, ActivationAndDeactivationShowInTheStatus) {

  NullTracker tracker;

  EXPECT_FALSE(tracker.getStatus().active);

  const auto result = tracker.activate(std::nullopt);
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.message, "activated");
  EXPECT_TRUE(tracker.getStatus().active);

  tracker.deactivate();
  EXPECT_FALSE(tracker.getStatus().active);
}

TEST(NullTracker, ItStartsWithTheCallbacksDisabledAndSwitchesThemAsUpstreamAnswers) {

  NullTracker tracker;

  EXPECT_FALSE(tracker.getStatus().callbacks_enabled);

  auto result = tracker.enableCallbacks(false);
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.message, "callbacks were already disabled");

  result = tracker.enableCallbacks(true);
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.message, "callbacks enabled");
  EXPECT_TRUE(tracker.getStatus().callbacks_enabled);

  result = tracker.enableCallbacks(false);
  EXPECT_EQ(result.message, "callbacks disabled");
}

TEST(NullTracker, ItImplementsNoCommandAndNoReset) {

  NullTracker tracker;

  EXPECT_FALSE(tracker.resetStatic());
  EXPECT_FALSE(tracker.setReference({}).success);
  EXPECT_FALSE(tracker.setVelocityReference({}).success);
  EXPECT_FALSE(tracker.setTrajectoryReference({}).success);
  EXPECT_FALSE(tracker.hover().success);
  EXPECT_FALSE(tracker.setConstraints({}).success);
  EXPECT_FALSE(tracker.switchOdometrySource({}).success);
  EXPECT_FALSE(tracker.gotoTrajectoryStart().success);
  EXPECT_FALSE(tracker.startTrajectoryTracking().success);
  EXPECT_FALSE(tracker.stopTrajectoryTracking().success);
  EXPECT_FALSE(tracker.resumeTrajectoryTracking().success);
  EXPECT_EQ(tracker.hover().message, "hover() is not implemented by this tracker");
}

}  // namespace
