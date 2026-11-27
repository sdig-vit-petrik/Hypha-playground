// LineTracker as a plain class: a goto, a stop, a heading, a switch of trackers, the constraints.
// Upstream has no unit test of it (its one test, mrs_uav_trackers/test/line_tracker/line_tracker_goto,
// flies a simulated UAV under the whole MRS system), so the cases state what the code of upstream does.
// Every step of a flight is checked against the limits of the configuration.

#include "tracker_rig.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace {

using mrs_uav_trackers::line_tracker::LineTracker;
using mrs_uav_trackers::line_tracker::LineTrackerConfig;

constexpr double kEps = 1e-9;

mrs_msgs::Reference reference(double x, double y, double z, double heading) {
  mrs_msgs::Reference reference;
  reference.position.x = x;
  reference.position.y = y;
  reference.position.z = z;
  reference.heading    = heading;
  return reference;
}

/// The limits of a configuration, checked on every pair of consecutive commands of a flight.
class LimitsWatcher {
public:
  explicit LimitsWatcher(const LineTrackerConfig &config) : config_(config) {
  }

  void check(const mrs_msgs::TrackerCommand &cmd) {

    ASSERT_LE(rig::horizontalSpeed(cmd), config_.horizontal_speed + kEps);
    ASSERT_LE(std::abs(cmd.velocity.z), config_.vertical_speed + kEps);
    ASSERT_LE(std::abs(cmd.acceleration.z), config_.vertical_acceleration + kEps);
    ASSERT_GE(cmd.heading, 0.0);
    ASSERT_LT(cmd.heading, 2 * M_PI);

    if (previous_) {

      const double dvx = cmd.velocity.x - previous_->velocity.x;
      const double dvy = cmd.velocity.y - previous_->velocity.y;
      const double dvz = cmd.velocity.z - previous_->velocity.z;

      ASSERT_LE(std::hypot(dvx, dvy), config_.horizontal_acceleration * rig::kDt + kEps) << "horizontal acceleration at " << steps_;
      ASSERT_LE(std::abs(dvz), config_.vertical_acceleration * rig::kDt + kEps) << "vertical acceleration at " << steps_;

      // the heading is cyclic: the shortest way between two commands
      double dheading = std::fmod(cmd.heading - previous_->heading + 3 * M_PI, 2 * M_PI) - M_PI;
      // upstream snaps the heading to the goal once it is within 2 * rate * dt, after the step of rate * dt it just made
      ASSERT_LE(std::abs(dheading), 3 * config_.heading_rate * rig::kDt + kEps) << "heading rate at " << steps_;

      // a reference is a continuous curve: no jump above what the speed allows, plus the closing 5 % of the stop
      const double dx = std::hypot(cmd.position.x - previous_->position.x, cmd.position.y - previous_->position.y);
      ASSERT_LE(dx, config_.horizontal_speed * rig::kDt + 0.05 * 1.0 + kEps) << "position jump at " << steps_;
    }

    previous_ = cmd;
    steps_++;
  }

private:
  LineTrackerConfig                       config_;
  std::optional<mrs_msgs::TrackerCommand> previous_;
  int                                     steps_ = 0;
};

bool idle(const LineTracker &tracker) {
  return tracker.getStatus().state == mrs_msgs::TrackerStatus::STATE_IDLE;
}

/// Steps until the tracker idles and its heading is at `heading` (the heading is tracked beside the
/// state machine, which idles when the position is there); false when it does not within `max_steps`.
bool flyUntilIdle(rig::Flight &flight, LineTracker &tracker, LimitsWatcher &watcher, int max_steps, std::optional<double> heading = std::nullopt) {

  for (int i = 0; i < max_steps; i++) {

    const auto cmd = flight.step();

    EXPECT_TRUE(cmd.has_value());
    if (!cmd) {
      return false;
    }

    watcher.check(*cmd);

    if (::testing::Test::HasFatalFailure()) {
      return false;
    }

    const bool heading_there = !heading || std::abs(std::remainder(cmd->heading - *heading, 2 * M_PI)) < 1e-12;

    if (idle(tracker) && heading_there) {
      return true;
    }
  }

  return false;
}

class LineTrackerTest : public ::testing::Test {
protected:
  LineTrackerTest() : tracker(config), flight(tracker) {
  }

  /// The tracker has seen one UAV state and is active from a hover.
  void activateFromHover() {
    flight.settle();
    ASSERT_TRUE(tracker.activate({}).success);
  }

  LineTrackerConfig config = rig::lineTrackerConfig();
  LineTracker       tracker;
  rig::Flight       flight;
};

// | ------------------------- activation ------------------------ |

TEST_F(LineTrackerTest, ItRefusesToActivateBeforeItSawAUavState) {

  const auto result = tracker.activate({});

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "odometry not set");
  EXPECT_FALSE(tracker.getStatus().active);
}

TEST_F(LineTrackerTest, ItGivesNoCommandWhileItIsNotActive) {

  EXPECT_FALSE(flight.step().has_value());
  EXPECT_FALSE(flight.step().has_value());
}

TEST_F(LineTrackerTest, ActivatedFromAHoverItHoldsTheUavWhereItIs) {

  activateFromHover();

  for (int i = 0; i < 200; i++) {

    const auto cmd = flight.step();

    ASSERT_TRUE(cmd.has_value());
    EXPECT_DOUBLE_EQ(cmd->position.x, 0.0);
    EXPECT_DOUBLE_EQ(cmd->position.y, 0.0);
    EXPECT_DOUBLE_EQ(cmd->position.z, 2.0);
    EXPECT_DOUBLE_EQ(cmd->velocity.z, 0.0);
    EXPECT_DOUBLE_EQ(rig::horizontalSpeed(*cmd), 0.0);
  }

  EXPECT_TRUE(tracker.getStatus().active);
  EXPECT_TRUE(idle(tracker));
  EXPECT_FALSE(tracker.getStatus().have_goal);
}

TEST_F(LineTrackerTest, ItSetsEveryUseFlagOfTheCommandAndStampsItWithTheStep) {

  activateFromHover();

  const auto cmd = flight.step();

  ASSERT_TRUE(cmd.has_value());
  EXPECT_EQ(cmd->use_position_horizontal, 1);
  EXPECT_EQ(cmd->use_position_vertical, 1);
  EXPECT_EQ(cmd->use_velocity_horizontal, 1);
  EXPECT_EQ(cmd->use_velocity_vertical, 1);
  EXPECT_EQ(cmd->use_heading, 1);
  EXPECT_EQ(cmd->use_heading_rate, 1);
  EXPECT_EQ(cmd->use_acceleration, 1);
  EXPECT_EQ(cmd->use_orientation, 0);
  EXPECT_EQ(cmd->header.frame_id, "uav1/world_origin");
  EXPECT_EQ(cmd->header.stamp.secs, rig::stepAt(flight.nanos() - rig::kPeriod).stamp.secs);
  EXPECT_EQ(cmd->header.stamp.nsecs, rig::stepAt(flight.nanos() - rig::kPeriod).stamp.nsecs);
}

// | --------------------------- goto --------------------------- |

TEST_F(LineTrackerTest, AGotoAcceleratesWithinTheLimitsReachesTheGoalAndStopsThere) {

  activateFromHover();
  LimitsWatcher watcher(config);

  ASSERT_TRUE(tracker.setReference(reference(12.0, 4.0, 3.0, 0.0)).success);
  EXPECT_TRUE(tracker.getStatus().have_goal);
  EXPECT_EQ(tracker.getStatus().state, mrs_msgs::TrackerStatus::STATE_REFERENCE);

  ASSERT_TRUE(flyUntilIdle(flight, tracker, watcher, 5000));

  // it reached the goal
  ASSERT_TRUE(flight.last().has_value());
  EXPECT_DOUBLE_EQ(flight.last()->position.x, 12.0);
  EXPECT_DOUBLE_EQ(flight.last()->position.y, 4.0);
  EXPECT_DOUBLE_EQ(flight.last()->position.z, 3.0);

  // and it stays: no velocity, no drift
  for (int i = 0; i < 300; i++) {
    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    EXPECT_DOUBLE_EQ(cmd->position.x, 12.0);
    EXPECT_DOUBLE_EQ(cmd->position.y, 4.0);
    EXPECT_DOUBLE_EQ(cmd->position.z, 3.0);
    EXPECT_DOUBLE_EQ(rig::horizontalSpeed(*cmd), 0.0);
    EXPECT_DOUBLE_EQ(cmd->velocity.z, 0.0);
  }
  EXPECT_FALSE(tracker.getStatus().have_goal);
}

TEST_F(LineTrackerTest, ADistantGotoReachesTheSpeedLimitAndKeepsIt) {

  activateFromHover();
  LimitsWatcher watcher(config);

  ASSERT_TRUE(tracker.setReference(reference(40.0, 0.0, 2.0, 0.0)).success);

  // 3 s of acceleration, then the speed limit until the stopping distance of 4.5 m is left (at 11.3 s of 16.3 s)
  double top = 0;
  for (int i = 0; i < 1000; i++) {
    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    watcher.check(*cmd);
    top = std::max(top, rig::horizontalSpeed(*cmd));
  }

  EXPECT_NEAR(top, config.horizontal_speed, kEps);
  EXPECT_NEAR(rig::horizontalSpeed(*flight.last()), config.horizontal_speed, kEps);
}

TEST_F(LineTrackerTest, TheReferenceMovesOnTheLineToTheGoal) {

  activateFromHover();

  ASSERT_TRUE(tracker.setReference(reference(8.0, 6.0, 2.0, 0.0)).success);

  for (int i = 0; i < 400; i++) {
    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    // the line through (0, 0) and (8, 6): 6 x - 8 y = 0
    EXPECT_NEAR(6.0 * cmd->position.x - 8.0 * cmd->position.y, 0.0, 1e-6);
  }
}

TEST_F(LineTrackerTest, ANewGotoInFlightStopsFirstAndThenFliesToTheNewGoal) {

  activateFromHover();
  LimitsWatcher watcher(config);

  ASSERT_TRUE(tracker.setReference(reference(30.0, 0.0, 2.0, 0.0)).success);

  for (int i = 0; i < 400; i++) {
    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    watcher.check(*cmd);
  }
  ASSERT_GT(rig::horizontalSpeed(*flight.last()), 1.0);

  // the goal changes to the other side
  ASSERT_TRUE(tracker.setReference(reference(0.0, 10.0, 2.0, 0.0)).success);

  double slowest   = rig::horizontalSpeed(*flight.last());
  bool   turned    = false;
  int    steps     = 0;
  while (!idle(tracker) && steps < 6000) {

    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    watcher.check(*cmd);
    steps++;

    slowest = std::min(slowest, rig::horizontalSpeed(*cmd));
    if (cmd->velocity.y > 0.1) {
      turned = true;
      // the UAV had stopped before it flew at the new goal
      EXPECT_GT(steps, 100);
    }
  }

  EXPECT_TRUE(idle(tracker));
  EXPECT_TRUE(turned);
  EXPECT_DOUBLE_EQ(slowest, 0.0);
  EXPECT_DOUBLE_EQ(flight.last()->position.x, 0.0);
  EXPECT_DOUBLE_EQ(flight.last()->position.y, 10.0);
}

TEST_F(LineTrackerTest, AGotoToWhereItIsEndsAtOnce) {

  activateFromHover();
  LimitsWatcher watcher(config);

  ASSERT_TRUE(tracker.setReference(reference(0.0, 0.0, 2.0, 0.0)).success);
  ASSERT_TRUE(flyUntilIdle(flight, tracker, watcher, 200));
}

TEST_F(LineTrackerTest, AGotoDownwardIsFlownAtTheVerticalLimits) {

  activateFromHover();
  LimitsWatcher watcher(config);

  ASSERT_TRUE(tracker.setReference(reference(0.0, 0.0, 0.5, 0.0)).success);

  double lowest = 0;
  for (int i = 0; i < 2000 && !idle(tracker); i++) {
    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    watcher.check(*cmd);
    lowest = std::min(lowest, cmd->velocity.z);
  }

  EXPECT_TRUE(idle(tracker));
  EXPECT_LT(lowest, -0.5);
  EXPECT_DOUBLE_EQ(flight.last()->position.z, 0.5);
}

// | ------------------------ the heading ------------------------ |

TEST_F(LineTrackerTest, AHeadingReferenceTurnsAtTheHeadingRateAndStops) {

  activateFromHover();
  LimitsWatcher watcher(config);

  ASSERT_TRUE(tracker.setReference(reference(0.0, 0.0, 2.0, 2.0)).success);
  ASSERT_TRUE(flyUntilIdle(flight, tracker, watcher, 2000, 2.0));

  EXPECT_DOUBLE_EQ(flight.last()->heading, 2.0);

  // 2 rad at 0.5 rad/s are 4 s: the heading is still the same far later
  for (int i = 0; i < 100; i++) {
    EXPECT_DOUBLE_EQ(flight.step()->heading, 2.0);
  }
}

TEST_F(LineTrackerTest, AHeadingReferenceAcrossPiTurnsTheShortWayAround) {

  mrs_msgs::UavState start = rig::stateOf(0, 0, 2, 3.0);
  rig::Flight        other(tracker, start);
  other.settle();
  ASSERT_TRUE(tracker.activate({}).success);
  LimitsWatcher watcher(config);

  // 3.0 rad to -3.0 rad: 0.28 rad through pi, not 6 rad the other way
  ASSERT_TRUE(tracker.setReference(reference(0.0, 0.0, 2.0, -3.0)).success);

  int steps = 0;
  for (; steps < 2000; steps++) {
    const auto cmd = other.step();
    ASSERT_TRUE(cmd.has_value());
    watcher.check(*cmd);

    // the heading only ever rises, from 3.0 to 2 pi - 3.0, and never leaves that way
    EXPECT_GE(cmd->heading, 3.0 - 1e-12);
    EXPECT_LE(cmd->heading, 2 * M_PI - 3.0 + 1e-12);

    if (std::abs(std::remainder(cmd->heading - (2 * M_PI - 3.0), 2 * M_PI)) < 1e-12) {
      break;
    }
  }

  // the heading follows its goal with the gain of the configuration: 0.28 rad closing to 0.01 rad takes about 3.3 s
  EXPECT_LT(steps, 600);
  EXPECT_NEAR(other.last()->heading, 2 * M_PI - 3.0, 1e-9);
}

// | ---------------------------- hover --------------------------- |

TEST_F(LineTrackerTest, HoverBringsAFlyingReferenceToRestAtTheStoppingDistance) {

  activateFromHover();
  LimitsWatcher watcher(config);

  ASSERT_TRUE(tracker.setReference(reference(40.0, 0.0, 2.0, 0.0)).success);

  for (int i = 0; i < 400; i++) {
    ASSERT_TRUE(flight.step().has_value());
  }

  const double speed = rig::horizontalSpeed(*flight.last());
  const double x0    = flight.last()->position.x;
  ASSERT_GT(speed, 3.0 - 0.1);

  const auto result = tracker.hover();
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.message, "hover initiated");

  ASSERT_TRUE(flyUntilIdle(flight, tracker, watcher, 2000));

  // v^2 / (2 a), upstream's prediction from the speed of the UAV
  EXPECT_NEAR(flight.last()->position.x - x0, speed * speed / (2 * config.horizontal_acceleration), 0.1);
  EXPECT_DOUBLE_EQ(rig::horizontalSpeed(*flight.step()), 0.0);
  EXPECT_FALSE(tracker.getStatus().have_goal);
}

// | ---------------------- activate again ----------------------- |

TEST_F(LineTrackerTest, ActivatedWithTheLastCommandItContinuesFromItAndComesToRest) {

  activateFromHover();
  ASSERT_TRUE(tracker.setReference(reference(40.0, 0.0, 2.0, 0.0)).success);

  for (int i = 0; i < 400; i++) {
    ASSERT_TRUE(flight.step().has_value());
  }

  // the host hands this tracker's last command to the tracker that takes over, and back
  const mrs_msgs::TrackerCommand last = *flight.last();
  tracker.deactivate();
  EXPECT_FALSE(tracker.getStatus().active);
  EXPECT_FALSE(flight.step().has_value());

  const auto result = tracker.activate(last);
  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.message, "activated");

  // the first command is the old one, one loop later: the speed is one step of the deceleration lower, and the reference moves at that speed
  LimitsWatcher watcher(config);
  const auto    first = flight.step();
  ASSERT_TRUE(first.has_value());
  const double slower = rig::horizontalSpeed(last) - config.horizontal_acceleration * rig::kDt;
  EXPECT_NEAR(first->position.x, last.position.x + slower * rig::kDt, 1e-9);
  EXPECT_NEAR(rig::horizontalSpeed(*first), slower, 1e-9);
  watcher.check(*first);

  // it brakes to rest at the stopping distance of the velocity it was given, and holds there
  ASSERT_TRUE(flyUntilIdle(flight, tracker, watcher, 2000));
  const double speed = rig::horizontalSpeed(last);
  EXPECT_NEAR(flight.last()->position.x, last.position.x + speed * speed / (2 * config.horizontal_acceleration), 0.05);
}

TEST_F(LineTrackerTest, ActivatedWithoutALastCommandItStartsFromTheUavState) {

  rig::Flight moving(tracker, rig::stateOf(1.0, 2.0, 3.0, 0.5, 0.0, 0.0, 0.0));
  moving.settle();

  ASSERT_TRUE(tracker.activate(std::nullopt).success);

  const auto cmd = moving.step();
  ASSERT_TRUE(cmd.has_value());
  EXPECT_DOUBLE_EQ(cmd->position.x, 1.0);
  EXPECT_DOUBLE_EQ(cmd->position.y, 2.0);
  EXPECT_DOUBLE_EQ(cmd->position.z, 3.0);
  EXPECT_NEAR(cmd->heading, 0.5, 1e-12);
}

TEST_F(LineTrackerTest, ActivatedAfterInactiveUpdatesItUsesTheNewestUavState) {

  flight.settle();
  for (int i = 0; i < 50; i++) {
    flight.step();
  }

  flight.moveTo(rig::stateOf(5.0, -5.0, 4.0, 1.0));
  flight.step();

  ASSERT_TRUE(tracker.activate({}).success);

  const auto cmd = flight.step();
  ASSERT_TRUE(cmd.has_value());
  EXPECT_DOUBLE_EQ(cmd->position.x, 5.0);
  EXPECT_DOUBLE_EQ(cmd->position.y, -5.0);
  EXPECT_DOUBLE_EQ(cmd->position.z, 4.0);
}

TEST_F(LineTrackerTest, ResetStaticPutsTheReferenceOnTheUavAtRest) {

  EXPECT_FALSE(tracker.resetStatic()) << "not active";

  activateFromHover();
  ASSERT_TRUE(tracker.setReference(reference(40.0, 0.0, 2.0, 0.0)).success);
  for (int i = 0; i < 400; i++) {
    flight.step();
  }

  EXPECT_TRUE(tracker.resetStatic());

  const auto cmd = flight.step();
  ASSERT_TRUE(cmd.has_value());
  EXPECT_DOUBLE_EQ(rig::horizontalSpeed(*cmd), 0.0);
  EXPECT_TRUE(idle(tracker));
}

TEST_F(LineTrackerTest, SwitchingTheOdometrySourceMovesTheReferenceAndTheGoalByTheDifference) {

  activateFromHover();
  ASSERT_TRUE(tracker.setReference(reference(10.0, 0.0, 2.0, 0.0)).success);
  for (int i = 0; i < 100; i++) {
    flight.step();
  }
  const mrs_msgs::TrackerCommand before = *flight.last();

  // the new estimate has its origin 100 m away and is turned by 0.2 rad
  const auto result = tracker.switchOdometrySource(rig::stateOf(flight.state().pose.position.x + 100.0, 0.0, 2.0, 0.2));
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.message, "odometry source switched");

  flight.moveTo(rig::stateOf(flight.state().pose.position.x + 100.0, 0.0, 2.0, 0.2));
  const auto after = flight.step();
  ASSERT_TRUE(after.has_value());
  EXPECT_NEAR(after->position.x, before.position.x + 100.0 + rig::horizontalSpeed(before) * rig::kDt, 0.05);
}

// | ------------- what upstream does that a reader may not expect ------------- |

TEST_F(LineTrackerTest, AHoverWhileDescendingBrakesTheVerticalReferenceAtOnce) {

  // upstream's hover() takes the vertical speed from the UAV state with its sign, where everywhere
  // else the speed is a magnitude: a negative speed is below zero after one loop, so the reference
  // stops climbing or sinking in a single step instead of at the vertical acceleration
  activateFromHover();
  ASSERT_TRUE(tracker.setReference(reference(0.0, 0.0, -10.0, 0.0)).success);

  for (int i = 0; i < 300; i++) {
    flight.step();
  }
  ASSERT_LT(flight.last()->velocity.z, -0.9);

  ASSERT_TRUE(tracker.hover().success);
  const auto cmd = flight.step();

  ASSERT_TRUE(cmd.has_value());
  EXPECT_DOUBLE_EQ(cmd->velocity.z, 0.0);
}

TEST_F(LineTrackerTest, ReactivatedAfterAGotoInFlightItCreepsTowardTheGoalItJustSet) {

  // upstream keeps have_goal_ across a deactivation: after the stop of the motion the loop accelerates
  // toward goal_, which activate() has just put at the state, for one period
  activateFromHover();
  ASSERT_TRUE(tracker.setReference(reference(40.0, 0.0, 2.0, 0.0)).success);
  for (int i = 0; i < 300; i++) {
    flight.step();
  }

  tracker.deactivate();
  flight.moveTo(rig::stateOf(0, 0, 2, 0));
  flight.step();
  ASSERT_TRUE(tracker.activate(std::nullopt).success);

  double top = 0;
  for (int i = 0; i < 50; i++) {
    top = std::max(top, rig::horizontalSpeed(*flight.step()));
  }

  EXPECT_GT(top, 0.0);
  EXPECT_LE(top, 2 * config.horizontal_acceleration * rig::kDt + kEps);
}

// | ------------------------- constraints ------------------------ |

TEST_F(LineTrackerTest, TheConstraintsOverrideTheLimitsOfTheConfiguration) {

  activateFromHover();

  mrs_msgs::DynamicsConstraints constraints;
  constraints.horizontal_speed                 = 1.5;
  constraints.horizontal_acceleration          = 0.5;
  constraints.vertical_ascending_speed         = 0.4;
  constraints.vertical_ascending_acceleration  = 0.2;
  constraints.heading_speed                    = 0.25;

  const auto result = tracker.setConstraints(constraints);
  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.message, "constraints updated");

  LineTrackerConfig tighter = config;
  tighter.horizontal_speed        = 1.5;
  tighter.horizontal_acceleration = 0.5;
  tighter.vertical_speed          = 0.4;
  tighter.vertical_acceleration   = 0.2;
  tighter.heading_rate            = 0.25;
  LimitsWatcher watcher(tighter);

  ASSERT_TRUE(tracker.setReference(reference(8.0, 0.0, 3.0, 1.0)).success);

  double top = 0;
  int    steps = 0;
  while (!idle(tracker) && steps < 10000) {
    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    watcher.check(*cmd);
    top = std::max(top, rig::horizontalSpeed(*cmd));
    steps++;
  }

  EXPECT_TRUE(idle(tracker));
  EXPECT_NEAR(top, 1.5, kEps);
}

TEST_F(LineTrackerTest, ConstraintsThatWouldDivideByZeroAreRefusedAndChangeNothing) {

  mrs_msgs::DynamicsConstraints constraints;
  constraints.horizontal_speed                = 2.0;
  constraints.horizontal_acceleration         = 0.0;  // not set by the sender
  constraints.vertical_ascending_speed        = 1.0;
  constraints.vertical_ascending_acceleration = 1.0;
  constraints.heading_speed                   = 0.5;

  EXPECT_FALSE(tracker.setConstraints(constraints).success);

  constraints.horizontal_acceleration = std::nan("");
  EXPECT_FALSE(tracker.setConstraints(constraints).success);

  // the limits are those of the configuration
  activateFromHover();
  LimitsWatcher watcher(config);
  ASSERT_TRUE(tracker.setReference(reference(30.0, 0.0, 2.0, 0.0)).success);
  for (int i = 0; i < 800; i++) {
    const auto cmd = flight.step();
    ASSERT_TRUE(cmd.has_value());
    watcher.check(*cmd);
  }
  EXPECT_NEAR(rig::horizontalSpeed(*flight.last()), config.horizontal_speed, kEps);
}

// | ----------------- status and unsupported commands ----------------- |

TEST_F(LineTrackerTest, TheStatusFollowsTheActivationAndTheCallbacksSwitch) {

  EXPECT_FALSE(tracker.getStatus().active);
  EXPECT_TRUE(tracker.getStatus().callbacks_enabled);
  EXPECT_FALSE(tracker.getStatus().tracking_trajectory);

  EXPECT_TRUE(tracker.enableCallbacks(false).success);
  EXPECT_FALSE(tracker.getStatus().callbacks_enabled);
  EXPECT_EQ(tracker.enableCallbacks(false).message, "callbacks were already disabled");
  EXPECT_EQ(tracker.enableCallbacks(true).message, "callbacks enabled");

  activateFromHover();
  EXPECT_TRUE(tracker.getStatus().active);
  // activation starts by stopping the motion: not idle until the first loop has run
  EXPECT_EQ(tracker.getStatus().state, mrs_msgs::TrackerStatus::STATE_REFERENCE);
  for (int i = 0; i < 3; i++) {
    flight.step();
  }
  EXPECT_EQ(tracker.getStatus().state, mrs_msgs::TrackerStatus::STATE_IDLE);
}

TEST_F(LineTrackerTest, TheCommandsItDoesNotImplementAnswerNo) {

  EXPECT_FALSE(tracker.setVelocityReference({}).success);
  EXPECT_FALSE(tracker.setTrajectoryReference({}).success);
  EXPECT_FALSE(tracker.gotoTrajectoryStart().success);
  EXPECT_FALSE(tracker.startTrajectoryTracking().success);
  EXPECT_FALSE(tracker.stopTrajectoryTracking().success);
  EXPECT_FALSE(tracker.resumeTrajectoryTracking().success);
  EXPECT_EQ(tracker.setVelocityReference({}).message, "setVelocityReference() is not implemented by this tracker");
}

// | -------------------- the limits, as a property -------------------- |

TEST(LineTrackerProperty, ForAnyGoalAndAnyLimitsTheReferenceStaysWithinThemAndConverges) {

  std::mt19937                           random(42);
  std::uniform_real_distribution<double> position(-30.0, 30.0);
  std::uniform_real_distribution<double> height(0.5, 10.0);
  std::uniform_real_distribution<double> angle(-6.0, 6.0);
  std::uniform_real_distribution<double> speed(0.3, 6.0);
  std::uniform_real_distribution<double> acceleration(0.2, 3.0);

  for (int run = 0; run < 25; run++) {

    LineTrackerConfig config = rig::lineTrackerConfig();
    config.horizontal_speed        = speed(random);
    config.horizontal_acceleration = acceleration(random);
    config.vertical_speed          = speed(random);
    config.vertical_acceleration   = acceleration(random);
    config.heading_rate            = 0.2 + speed(random) / 4;

    LineTracker tracker(config);
    rig::Flight flight(tracker, rig::stateOf(position(random), position(random), height(random), angle(random)));
    flight.settle();
    ASSERT_TRUE(tracker.activate({}).success);

    LimitsWatcher watcher(config);
    const auto    goal = reference(position(random), position(random), height(random), angle(random));
    ASSERT_TRUE(tracker.setReference(goal).success);

    // a second goal, in flight, at a random moment
    std::uniform_int_distribution<int> when(50, 800);
    for (int i = when(random); i > 0; i--) {
      const auto cmd = flight.step();
      ASSERT_TRUE(cmd.has_value());
      watcher.check(*cmd);
      ASSERT_FALSE(::testing::Test::HasFatalFailure()) << "run " << run;
    }
    const auto second = reference(position(random), position(random), height(random), angle(random));
    ASSERT_TRUE(tracker.setReference(second).success);

    ASSERT_TRUE(flyUntilIdle(flight, tracker, watcher, 20000, second.heading)) << "run " << run << " did not converge";

    EXPECT_NEAR(flight.last()->position.x, second.position.x, 1e-9) << "run " << run;
    EXPECT_NEAR(flight.last()->position.y, second.position.y, 1e-9) << "run " << run;
    EXPECT_NEAR(flight.last()->position.z, second.position.z, 1e-9) << "run " << run;
    EXPECT_NEAR(std::remainder(flight.last()->heading - second.heading, 2 * M_PI), 0.0, 1e-9) << "run " << run;
  }
}

}  // namespace
