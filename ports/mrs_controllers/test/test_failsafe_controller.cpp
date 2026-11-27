// The FailsafeController as a plain class: activation, the descent (throttle ramps down at the
// configured rate, the attitude stays level at the heading of the activation), the limits of the
// attitude rate, the use of the mass and of the throttle model, every output modality, and what it
// does without an orientation. No node, no bus. The expected numbers are written out in the test, not
// computed by the code under test (the legacy throttle model: sqrt(F / N) * a + b).

#include "controller_rig.h"

#include <hypha/hypha.h>

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <string>

namespace {

using mrs_uav_controllers::failsafe_controller::FailsafeController;
using mrs_uav_controllers::failsafe_controller::FailsafeControllerConfig;
using mrs_uav_managers::ControlOutputModalities;
using mrs_uav_managers::ControllerContext;

constexpr double kInitialThrottle = 0.98;
constexpr double kRate            = 0.015;

/// A controller on the production numbers, activated at heading `heading` of the hardware API.
struct Descent {
  explicit Descent(ControlOutputModalities modalities = rig::attitudeRateOnly(), FailsafeControllerConfig config = rig::failsafeConfig(), bool model = true)
      : controller(config, rig::context(modalities, model)), stepper(controller) {
  }

  /// activated, with the limits of the production file (20, 20, 10 rad/s)
  void activate(double heading = 0.0, const mrs_uav_managers::ControlOutput &last = rig::lastOutput()) {
    controller.setConstraints(rig::rateLimits(20, 20, 10));
    ASSERT_TRUE(stepper.activate(last, rig::orientation(0, 0, heading)).success);
  }

  FailsafeController                           controller;
  rig::Stepper<FailsafeController>             stepper;
};

ControlOutputModalities only(bool ControlOutputModalities::*modality) {
  ControlOutputModalities modalities;
  modalities.*modality = true;
  return modalities;
}

// | ------------------------- activation ------------------------ |

TEST(FailsafeActivation, IsRefusedWithoutTheLastOutputOfTheController) {

  Descent d;

  const auto result = d.stepper.activate(mrs_uav_managers::ControlOutput{});

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "activated without getting the last controller's command");
  EXPECT_FALSE(d.controller.getStatus().active);
}

TEST(FailsafeActivation, TakesOverFromTheLastOutputAndReportsItself) {

  Descent d;

  const auto result = d.stepper.activate();

  EXPECT_TRUE(result.success);
  EXPECT_TRUE(d.controller.getStatus().active);
}

TEST(FailsafeActivation, AnInactiveControllerGivesNoOutput) {

  Descent d;

  const mrs_uav_managers::ControlOutput output = d.stepper.active(rig::stateOf(0, 0, 0));

  EXPECT_FALSE(output.control_output.has_value());
  EXPECT_TRUE(output.diagnostics.controller.empty());
}

TEST(FailsafeActivation, DeactivationStopsTheOutputAndReactivationStartsTheDescentAgain) {

  Descent d;
  d.activate();

  for (int i = 0; i < 100; i++) {
    d.stepper.active(rig::stateOf(0, 0, 0));
  }
  d.controller.deactivate();

  EXPECT_FALSE(d.controller.getStatus().active);
  EXPECT_FALSE(d.stepper.active(rig::stateOf(0, 0, 0)).control_output.has_value());

  ASSERT_TRUE(d.stepper.activate().success);
  const auto output = d.stepper.active(rig::stateOf(0, 0, 0));

  EXPECT_NEAR(rig::attitudeRate(output).throttle, kInitialThrottle * rig::hoverThrottle(2.0) - kRate * rig::kDt, 1e-12);
}

TEST(FailsafeActivation, TheOutputIsNamedAfterTheController) {

  Descent d;
  d.activate();

  EXPECT_EQ(d.stepper.active(rig::stateOf(0, 0, 0)).diagnostics.controller, "FailsafeController");
}

// | -------------------------- the descent ------------------------- |

TEST(FailsafeDescent, TheThrottleStartsBelowHoverAndRampsDownAtTheConfiguredRate) {

  Descent d;
  d.activate();

  const double start = kInitialThrottle * rig::hoverThrottle(2.0);  // sqrt(2 * 9.81 / 4) * 0.248316 = 0.549951 at hover

  EXPECT_NEAR(rig::hoverThrottle(2.0), 0.549951, 1e-6);

  // the first step after the activation takes 10 ms whatever the clock said; every later step takes the time between steps
  for (int step = 1; step <= 500; step++) {
    const double throttle = rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0))).throttle;
    ASSERT_NEAR(throttle, start - kRate * rig::kDt * step, 1e-12) << "step " << step;
  }
}

TEST(FailsafeDescent, TheThrottleFollowsTheClockNotTheNumberOfSteps) {

  Descent d;
  d.activate();
  d.stepper.active(rig::stateOf(0, 0, 0));  // the first step: 10 ms

  const double before = rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0), 25'000'000)).throttle;  // this step is 10 ms after the previous
  const double after  = rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0), 10'000'000)).throttle;  // this one is 25 ms after

  EXPECT_NEAR(before - after, kRate * 0.025, 1e-12);
}

TEST(FailsafeDescent, TheThrottleReachesZeroAndStaysThere) {

  FailsafeControllerConfig config = rig::failsafeConfig();
  config.throttle_decrease_rate   = 0.5;

  Descent d(rig::attitudeRateOnly(), config);
  d.activate();

  double throttle = 1;

  for (int step = 0; step < 400; step++) {
    const double next = rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0))).throttle;
    ASSERT_LE(next, throttle);
    ASSERT_GE(next, 0.0);
    throttle = next;
  }

  EXPECT_EQ(throttle, 0.0);  // 0.54 / 0.5 = 1.1 s
}

TEST(FailsafeDescent, TheThrottleIsLimitedToOne) {

  // a UAV whose throttle model gives more than the full throttle for its weight: 0.98 * 1.2 is clamped
  ControllerContext context = rig::context();
  context.throttle_model    = mrs_lib::quadratic_throttle_model::motor_params_t(4, 0.6, 0.0);  // sqrt(4.905) * 0.6 = 1.329

  FailsafeController controller(rig::failsafeConfig(), context);
  rig::Stepper<FailsafeController> stepper(controller);
  controller.setConstraints(rig::rateLimits(20, 20, 10));
  ASSERT_TRUE(stepper.activate().success);

  // the throttle model gives 1.30 at hover, 0.98 of it is still over the full throttle
  EXPECT_EQ(rig::attitudeRate(stepper.active(rig::stateOf(0, 0, 0))).throttle, 1.0);
}

TEST(FailsafeDescent, ANotANumberThrottleIsReplacedByZero) {

  FailsafeControllerConfig config = rig::failsafeConfig();
  config.throttle_decrease_rate   = std::numeric_limits<double>::quiet_NaN();

  Descent d(rig::attitudeRateOnly(), config);
  d.activate();

  EXPECT_EQ(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0))).throttle, 0.0);
}

TEST(FailsafeDescent, TheAttitudeIsLevelAtTheHeadingOfTheActivation) {

  Descent d;
  d.activate(0.8);

  // the UAV is level at that heading: no rate is commanded
  for (int step = 0; step < 50; step++) {
    const auto cmd = rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0.8)));
    ASSERT_NEAR(cmd.body_rate.x, 0.0, 1e-12);
    ASSERT_NEAR(cmd.body_rate.y, 0.0, 1e-12);
    ASSERT_NEAR(cmd.body_rate.z, 0.0, 1e-12);
  }
}

TEST(FailsafeDescent, AnAttitudeCommandHoldsTheHeadingOfTheActivation) {

  Descent d(only(&ControlOutputModalities::attitude));
  d.activate(-1.1);

  const auto cmd = rig::command<mrs_msgs::HwApiAttitudeCmd>(d.stepper.active(rig::stateOf(0, 0, 0)));

  const geometry_msgs::Quaternion expected = rig::quaternion(0, 0, -1.1);
  EXPECT_NEAR(cmd.orientation.x, expected.x, 1e-12);
  EXPECT_NEAR(cmd.orientation.y, expected.y, 1e-12);
  EXPECT_NEAR(cmd.orientation.z, expected.z, 1e-12);
  EXPECT_NEAR(cmd.orientation.w, expected.w, 1e-12);
  EXPECT_NEAR(cmd.throttle, kInitialThrottle * rig::hoverThrottle(2.0) - kRate * rig::kDt, 1e-12);
}

TEST(FailsafeDescent, TheHeadingIsSetOnceAndLaterOrientationsAreIgnored) {

  Descent d;
  d.activate(0.4);

  // the host passes the newest orientation in every step: the controller does not follow it
  for (int step = 0; step < 10; step++) {
    const auto context = rig::StepContext{rig::stepAt(rig::kStart + step * rig::kPeriod), rig::orientation(0, 0, 2.0)};
    const auto output  = d.controller.updateActive(rig::stateOf(0, 0, 0.4), rig::trackerCommand(), context);
    ASSERT_NEAR(rig::attitudeRate(output).body_rate.z, 0.0, 1e-12);
  }
}

// | --------------------- attitude rate and limits --------------------- |

TEST(FailsafeRates, ATiltedUavIsRolledBackAtKqTimesTheErrorOnEveryAxis) {

  Descent d;
  d.activate(0.0);

  // the orientation error is sin(angle) for a rotation about one axis: the rate is -kq sin(angle) (kq = 3), towards level
  const auto roll  = rig::attitudeRate(d.stepper.active(rig::stateOf(0.2, 0, 0))).body_rate;
  const auto pitch = rig::attitudeRate(d.stepper.active(rig::stateOf(0, -0.15, 0))).body_rate;
  const auto yaw   = rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0.3))).body_rate;

  EXPECT_NEAR(roll.x, -3.0 * std::sin(0.2), 1e-12);
  EXPECT_NEAR(roll.y, 0.0, 1e-12);
  EXPECT_NEAR(roll.z, 0.0, 1e-12);

  EXPECT_NEAR(pitch.y, 3.0 * std::sin(0.15), 1e-12);
  EXPECT_NEAR(pitch.x, 0.0, 1e-12);

  EXPECT_NEAR(yaw.z, -3.0 * std::sin(0.3), 1e-12);
  EXPECT_NEAR(yaw.x, 0.0, 1e-12);
}

TEST(FailsafeRates, TheUavTurnsTowardsTheHeadingOfTheHardwareApi) {

  Descent d;
  d.activate(1.2);

  // the state estimate says 0.5 rad, the hardware API said 1.2: the setpoint is the second
  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0.5))).body_rate.z, 3.0 * std::sin(0.7), 1e-12);
}

TEST(FailsafeRates, EachRateIsLimitedByItsConstraint) {

  Descent d;
  d.activate(0.0);
  d.controller.setConstraints(rig::rateLimits(1.0, 2.0, 0.5));

  // -3 sin(1.2) = -2.80, 3 sin(1.0) = 2.52, -3 sin(0.9) = -2.35: all beyond their limit
  const auto roll  = rig::attitudeRate(d.stepper.active(rig::stateOf(1.2, 0, 0))).body_rate;
  const auto pitch = rig::attitudeRate(d.stepper.active(rig::stateOf(0, -1.0, 0))).body_rate;
  const auto yaw   = rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0.9))).body_rate;

  EXPECT_EQ(roll.x, -1.0);
  EXPECT_EQ(pitch.y, 2.0);
  EXPECT_EQ(yaw.z, -0.5);

  // a small error stays under its limit
  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0.1, 0, 0))).body_rate.x, -3.0 * std::sin(0.1), 1e-12);
}

TEST(FailsafeRates, WithoutConstraintsNoRotationIsCommanded) {

  // upstream's constraints are all zero until the manager sends some, and the rates are saturated by them: kept
  FailsafeController               controller(rig::failsafeConfig(), rig::context());
  rig::Stepper<FailsafeController> stepper(controller);
  ASSERT_TRUE(stepper.activate().success);

  const auto cmd = rig::attitudeRate(stepper.active(rig::stateOf(0.5, 0.5, 0.5)));

  EXPECT_EQ(cmd.body_rate.x, 0.0);
  EXPECT_EQ(cmd.body_rate.y, 0.0);
  EXPECT_EQ(cmd.body_rate.z, 0.0);
  EXPECT_GT(cmd.throttle, 0.5);
}

TEST(FailsafeRates, SettingConstraintsIsAnsweredAndReplacesTheLimits) {

  Descent d;
  d.activate(0.0);

  const auto result = d.controller.setConstraints(rig::rateLimits(0.1, 0.1, 0.1));

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.message, "constraints updated");
  EXPECT_EQ(rig::attitudeRate(d.stepper.active(rig::stateOf(0.5, 0, 0))).body_rate.x, -0.1);

  d.controller.setConstraints(rig::rateLimits(0.3, 0.1, 0.1));
  EXPECT_EQ(rig::attitudeRate(d.stepper.active(rig::stateOf(0.5, 0, 0))).body_rate.x, -0.3);
}

// | ------------------------- the heading ------------------------- |

TEST(FailsafeHeading, WithoutAnOrientationFromTheHardwareApiItActivatesAtHeadingZero) {

  Descent d;
  d.controller.setConstraints(rig::rateLimits(20, 20, 10));

  // activated, since upstream was: the log has the error
  ASSERT_TRUE(d.stepper.activate(rig::lastOutput(), std::nullopt).success);

  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0.4))).body_rate.z, -3.0 * std::sin(0.4), 1e-12);
}

TEST(FailsafeHeading, AnOrientationThatIsNoRotationGivesANotANumberHeadingAndTheNextUpdateThrows) {

  // upstream's fallback from getHeading() to getYaw() catches exceptions, and a quaternion of zeros throws none: the heading
  // is NaN, and AttitudeConverter refuses to make an attitude of it in the next update. Kept as it is (the report has it).
  Descent d;
  d.controller.setConstraints(rig::rateLimits(20, 20, 10));

  geometry_msgs::QuaternionStamped broken;  // all zero: not a quaternion
  ASSERT_TRUE(d.stepper.activate(rig::lastOutput(), broken).success);

  EXPECT_THROW(d.stepper.active(rig::stateOf(0, 0, 0.4)), std::exception);
}

TEST(FailsafeHeading, AnOldOrientationIsUsedAsItIs) {

  Descent d;
  d.controller.setConstraints(rig::rateLimits(20, 20, 10));

  // the sample is ten minutes older than the step: the controller does not look at the age
  geometry_msgs::QuaternionStamped old = rig::orientation(0, 0, 0.9);
  old.header.stamp.secs                = 19;
  ASSERT_TRUE(d.stepper.activate(rig::lastOutput(), old).success);

  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0.9))).body_rate.z, 0.0, 1e-12);
}

TEST(FailsafeHeading, ATiltedOrientationGivesItsHeadingNotItsYaw) {

  Descent d;
  d.controller.setConstraints(rig::rateLimits(20, 20, 10));

  // rolled 0.3 and pitched 0.2 at yaw 0.7: the heading is the one of the projected body x axis, which upstream's AttitudeConverter computes
  ASSERT_TRUE(d.stepper.activate(rig::lastOutput(), rig::orientation(0.3, 0.2, 0.7)).success);

  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0.7))).body_rate.z, 0.0, 1e-9);
}

// | ------------------ the mass and the throttle model ------------------ |

TEST(FailsafeThrottle, TheInitialThrottleIsTheHoverThrottleOfTheMassTimesThePercentage) {

  Descent d;
  d.activate();

  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0))).throttle + kRate * rig::kDt, 0.98 * std::sqrt(2.0 * 9.81 / 4) * 0.248316, 1e-12);
}

TEST(FailsafeThrottle, TheMassDifferenceOfTheLastOutputIsAddedWhileTheMassEstimatorRuns) {

  Descent d;
  d.activate(0.0, rig::lastOutput(true, 0.3));

  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0))).throttle + kRate * rig::kDt, 0.98 * std::sqrt(2.3 * 9.81 / 4) * 0.248316, 1e-12);
}

TEST(FailsafeThrottle, TheMassDifferenceIsIgnoredWhenTheMassEstimatorDoesNotRun) {

  Descent d;
  d.activate(0.0, rig::lastOutput(false, 0.3));

  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(rig::stateOf(0, 0, 0))).throttle + kRate * rig::kDt, 0.98 * rig::hoverThrottle(2.0), 1e-12);
}

TEST(FailsafeThrottle, TheFullQuadraticModelSolvesForTheThrottle) {

  // F = N (a T^2 + b T + c) = 4 (8 T^2 + T + 0.1) = 2 * 9.81
  ControllerContext context = rig::context();
  context.throttle_model    = mrs_lib::quadratic_throttle_model::motor_params_t(4, 8.0, 1.0, 0.1);

  FailsafeController               controller(rig::failsafeConfig(), context);
  rig::Stepper<FailsafeController> stepper(controller);
  controller.setConstraints(rig::rateLimits(20, 20, 10));
  ASSERT_TRUE(stepper.activate().success);

  const double force_per_motor = 2.0 * 9.81 / 4;
  const double root            = (-1.0 + std::sqrt(1.0 - 4.0 * 8.0 * (0.1 - force_per_motor))) / (2.0 * 8.0);

  EXPECT_NEAR(root, 0.7150, 1e-3);
  EXPECT_NEAR(rig::attitudeRate(stepper.active(rig::stateOf(0, 0, 0))).throttle + kRate * rig::kDt, 0.98 * root, 1e-12);
}

TEST(FailsafeThrottle, TheLinearModelSolvesForTheThrottle) {

  // F = N (b T + c) = 4 (7 T + 0.3), no quadratic term
  ControllerContext context = rig::context();
  context.throttle_model    = mrs_lib::quadratic_throttle_model::motor_params_t(4, 0.0, 7.0, 0.3);

  FailsafeController               controller(rig::failsafeConfig(), context);
  rig::Stepper<FailsafeController> stepper(controller);
  controller.setConstraints(rig::rateLimits(20, 20, 10));
  ASSERT_TRUE(stepper.activate().success);

  EXPECT_NEAR(rig::attitudeRate(stepper.active(rig::stateOf(0, 0, 0))).throttle + kRate * rig::kDt, 0.98 * (2.0 * 9.81 / 4 - 0.3) / 7.0, 1e-12);
}

TEST(FailsafeThrottle, AHeavierUavNeedsMoreThrottle) {

  ControllerContext context = rig::context();
  context.mass              = 3.0;

  FailsafeController               controller(rig::failsafeConfig(), context);
  rig::Stepper<FailsafeController> stepper(controller);
  controller.setConstraints(rig::rateLimits(20, 20, 10));
  ASSERT_TRUE(stepper.activate().success);

  EXPECT_NEAR(rig::attitudeRate(stepper.active(rig::stateOf(0, 0, 0))).throttle + kRate * rig::kDt, 0.98 * std::sqrt(3.0 * 9.81 / 4) * 0.248316, 1e-12);
}

// | ------------------------- the modalities ------------------------- |

TEST(FailsafeModalities, PositionGivesNoCommand) {

  Descent d(only(&ControlOutputModalities::position));
  d.activate();

  const auto output = d.stepper.active(rig::stateOf(0, 0, 0));

  EXPECT_FALSE(output.control_output.has_value());
  EXPECT_EQ(output.diagnostics.controller, "FailsafeController");
}

TEST(FailsafeModalities, VelocityAndHeadingDescendsAtTheDescendSpeed) {

  Descent d(only(&ControlOutputModalities::velocity_hdg));
  d.activate(0.6);

  const auto cmd = rig::command<mrs_msgs::HwApiVelocityHdgCmd>(d.stepper.active(rig::stateOf(0, 0, 0.6)));

  EXPECT_EQ(cmd.velocity.x, 0.0);
  EXPECT_EQ(cmd.velocity.y, 0.0);
  EXPECT_EQ(cmd.velocity.z, -1.0);
  EXPECT_NEAR(cmd.heading, 0.6, 1e-12);
}

TEST(FailsafeModalities, VelocityAndHeadingRateDescendsAndHoldsTheHeading) {

  Descent d(only(&ControlOutputModalities::velocity_hdg_rate));
  d.activate(0.6);

  const auto cmd = rig::command<mrs_msgs::HwApiVelocityHdgRateCmd>(d.stepper.active(rig::stateOf(0, 0, 0.6)));

  EXPECT_EQ(cmd.velocity.z, -1.0);
  EXPECT_EQ(cmd.heading_rate, 0.0);
}

TEST(FailsafeModalities, AccelerationAndHeadingDescendsAtTheDescendAcceleration) {

  Descent d(only(&ControlOutputModalities::acceleration_hdg));
  d.activate(-0.6);

  const auto cmd = rig::command<mrs_msgs::HwApiAccelerationHdgCmd>(d.stepper.active(rig::stateOf(0, 0, -0.6)));

  EXPECT_EQ(cmd.acceleration.x, 0.0);
  EXPECT_EQ(cmd.acceleration.y, 0.0);
  EXPECT_EQ(cmd.acceleration.z, -0.2);
  EXPECT_NEAR(cmd.heading, -0.6, 1e-12);
}

TEST(FailsafeModalities, AccelerationAndHeadingRateDescendsAndHoldsTheHeading) {

  Descent d(only(&ControlOutputModalities::acceleration_hdg_rate));
  d.activate();

  const auto cmd = rig::command<mrs_msgs::HwApiAccelerationHdgRateCmd>(d.stepper.active(rig::stateOf(0, 0, 0)));

  EXPECT_EQ(cmd.acceleration.z, -0.2);
  EXPECT_EQ(cmd.heading_rate, 0.0);
}

TEST(FailsafeModalities, ADescendSpeedOfEitherSignIsADescent) {

  FailsafeControllerConfig config = rig::failsafeConfig();
  config.descend_speed            = -2.5;
  config.descend_acceleration     = -0.4;

  Descent velocity(only(&ControlOutputModalities::velocity_hdg), config);
  velocity.activate();
  EXPECT_EQ(std::get<mrs_msgs::HwApiVelocityHdgCmd>(velocity.stepper.active(rig::stateOf(0, 0, 0)).control_output.value()).velocity.z, -2.5);

  Descent acceleration(only(&ControlOutputModalities::acceleration_hdg), config);
  acceleration.activate();
  EXPECT_EQ(std::get<mrs_msgs::HwApiAccelerationHdgCmd>(acceleration.stepper.active(rig::stateOf(0, 0, 0)).control_output.value()).acceleration.z, -0.4);
}

TEST(FailsafeModalities, ControlGroupCommandsTheRateErrorTimesTheInertia) {

  Descent d(only(&ControlOutputModalities::control_group));
  d.activate();

  mrs_msgs::UavState state = rig::stateOf(0, 0, 0);
  state.velocity.angular.x = 0.1;
  state.velocity.angular.y = -0.2;
  state.velocity.angular.z = 0.3;

  const auto cmd = rig::command<mrs_msgs::HwApiControlGroupCmd>(d.stepper.active(state));

  // the level UAV wants no rate: the action is -rate * inertia * kw (kw = 3)
  EXPECT_NEAR(cmd.roll, -0.1 * 0.0217 * 3.0, 1e-7);
  EXPECT_NEAR(cmd.pitch, 0.2 * 0.0217 * 3.0, 1e-7);
  EXPECT_NEAR(cmd.yaw, -0.3 * 0.04 * 3.0, 1e-7);
  EXPECT_NEAR(cmd.throttle, kInitialThrottle * rig::hoverThrottle(2.0) - kRate * rig::kDt, 1e-7);
}

TEST(FailsafeModalities, ActuatorsCommandsTheMixedControlGroup) {

  Descent d(only(&ControlOutputModalities::actuators));
  d.activate();

  mrs_msgs::UavState state = rig::stateOf(0, 0, 0);
  state.velocity.angular.z = 0.5;

  const auto cmd = rig::command<mrs_msgs::HwApiActuatorCmd>(d.stepper.active(state));

  // yaw action -0.5 * 0.04 * 3 = -0.06; the mixer of the test gives each motor 0.25 of it with the sign of its column
  const double throttle = kInitialThrottle * rig::hoverThrottle(2.0) - kRate * rig::kDt;

  ASSERT_EQ(cmd.motors.size(), 4U);
  EXPECT_NEAR(cmd.motors[0], throttle - 0.25 * 0.06, 1e-6);
  EXPECT_NEAR(cmd.motors[1], throttle - 0.25 * 0.06, 1e-6);
  EXPECT_NEAR(cmd.motors[2], throttle + 0.25 * 0.06, 1e-6);
  EXPECT_NEAR(cmd.motors[3], throttle + 0.25 * 0.06, 1e-6);
}

TEST(FailsafeModalities, TheHighestModalityOfTheHardwareApiIsTheOneCommanded) {

  ControlOutputModalities all;
  all.actuators     = true;
  all.control_group = true;
  all.attitude_rate = true;
  all.attitude      = true;

  Descent d(all);
  d.activate();

  EXPECT_TRUE(std::holds_alternative<mrs_msgs::HwApiAttitudeCmd>(d.stepper.active(rig::stateOf(0, 0, 0)).control_output.value()));
}

TEST(FailsafeModalities, EveryCommandIsStampedWithTheStampOfTheStep) {

  for (bool ControlOutputModalities::*modality : {&ControlOutputModalities::velocity_hdg, &ControlOutputModalities::acceleration_hdg_rate,
                                                  &ControlOutputModalities::attitude, &ControlOutputModalities::attitude_rate,
                                                  &ControlOutputModalities::control_group, &ControlOutputModalities::actuators}) {

    Descent d(only(modality));
    d.activate();

    const hypha::CycleTime time   = rig::stepAt(d.stepper.nanos());
    const auto             output = d.stepper.active(rig::stateOf(0, 0, 0));

    const hypha_msgs::RosTime stamp = std::visit(
        [](const auto &cmd) {
          if constexpr (requires { cmd.header; }) {
            return cmd.header.stamp;
          } else {
            return cmd.stamp;
          }
        },
        output.control_output.value());

    EXPECT_EQ(stamp, time.stamp);
  }
}

// | ------------------ what is refused when it is built ------------------ |

TEST(FailsafeBuild, NoModalityIsRefused) {
  EXPECT_THROW(FailsafeController(rig::failsafeConfig(), rig::context(ControlOutputModalities{})), hypha::ConfigError);
}

TEST(FailsafeBuild, ALowModalityWithoutTheDetailedModelIsRefused) {

  EXPECT_THROW(FailsafeController(rig::failsafeConfig(), rig::context(only(&ControlOutputModalities::control_group), false)), hypha::ConfigError);
  EXPECT_THROW(FailsafeController(rig::failsafeConfig(), rig::context(only(&ControlOutputModalities::actuators), false)), hypha::ConfigError);
}

TEST(FailsafeBuild, AHighModalityNeedsNoDetailedModel) {

  for (bool ControlOutputModalities::*modality : {&ControlOutputModalities::position, &ControlOutputModalities::attitude, &ControlOutputModalities::attitude_rate}) {
    EXPECT_NO_THROW(FailsafeController(rig::failsafeConfig(), rig::context(only(modality), false)));
  }
}

// | ------------------------ the clock of the step ----------------------- |

TEST(FailsafeClock, TheFirstActiveStepAfterTheActivationTakesTenMillisecondsWhateverTheClockSaid) {

  Descent d;
  d.activate();

  d.stepper.inactive(rig::stateOf(0, 0, 0));  // the controller keeps the time of the last inactive update ...
  ASSERT_TRUE(d.stepper.activate().success);
  const auto output = d.stepper.active(rig::stateOf(0, 0, 0), 5'000'000'000);

  // ... but the activation made the next step a first one
  EXPECT_NEAR(rig::attitudeRate(output).throttle, kInitialThrottle * rig::hoverThrottle(2.0) - kRate * 0.01, 1e-12);
}

TEST(FailsafeClock, AnInactiveUpdateAfterTheActivationMakesTheNextStepUseTheClock) {

  // upstream's updateInactive() clears the first-iteration flag, and the activation sets it: kept as it is
  Descent d;
  d.activate();
  d.stepper.inactive(rig::stateOf(0, 0, 0), 40'000'000);
  const auto output = d.stepper.active(rig::stateOf(0, 0, 0));

  EXPECT_NEAR(rig::attitudeRate(output).throttle, kInitialThrottle * rig::hoverThrottle(2.0) - kRate * 0.04, 1e-12);
}

TEST(FailsafeClock, ATimeThatWentBackIsAnError) {

  Descent d;
  d.activate();

  const auto state   = rig::stateOf(0, 0, 0);
  const auto earlier = rig::StepContext{rig::stepAt(rig::kStart - 1), {}};

  d.stepper.active(state);
  EXPECT_THROW(d.controller.updateActive(state, rig::trackerCommand(), earlier), std::logic_error);
  EXPECT_THROW(d.controller.updateInactive(state, rig::trackerCommand(), earlier), std::logic_error);
}

TEST(FailsafeClock, TheStateIsUsedAsItIsHoweverOldItIs) {

  // the controller reads no age: a state from the first step flies the rate of the last
  Descent d;
  d.activate();

  mrs_msgs::UavState old = rig::stateOf(0.3, 0, 0);
  old.header.stamp.secs  = 1;

  EXPECT_NEAR(rig::attitudeRate(d.stepper.active(old)).body_rate.x, -3.0 * std::sin(0.3), 1e-12);
}

// | ---------------------- the optional commands ---------------------- |

TEST(FailsafeCommands, TheOnesItDoesNotNeedAreHarmlessOrAnswerNotImplemented) {

  Descent d;
  d.activate();

  d.controller.switchOdometrySource(rig::stateOf(0, 0, 0));
  d.controller.resetDisturbanceEstimators();

  EXPECT_TRUE(d.controller.getStatus().active);
}

// | --------------------------- configuration --------------------------- |

class FailsafeConfig : public ::testing::Test {
protected:
  /// The table `[failsafe]` of a parameter file with `text` in place of its keys.
  mrs_uav_controllers::failsafe_controller::FailsafeControllerConfig read(const std::string &text) {
    const std::string file = std::string(::testing::TempDir()) + "failsafe_config.toml";
    {
      std::ofstream out(file);
      out << "[failsafe]\n" << text;
    }
    hypha::ConfigContext context(file);
    return FailsafeControllerConfig::read(hypha::config("failsafe"));
  }

  static std::string keys(const std::string &rate = "0.015", const std::string &percentage = "0.98", const std::string &kq = "3.0", const std::string &kw = "3.0") {
    return "[failsafe.throttle_output]\nthrottle_decrease_rate = " + rate + "\ninitial_throttle_percentage = " + percentage +
           "\n[failsafe.attitude_controller.gains]\nkp = " + kq + "\n[failsafe.rate_controller.gains]\nkp = " + kw +
           "\n[failsafe.velocity_output]\ndescend_speed = 1.0\n[failsafe.acceleration_output]\ndescend_acceleration = 0.2\n";
  }
};

TEST_F(FailsafeConfig, ReadsTheKeysOfTheTable) {

  const auto config = read(keys());

  EXPECT_EQ(config.throttle_decrease_rate, 0.015);
  EXPECT_EQ(config.initial_throttle_percentage, 0.98);
  EXPECT_EQ(config.kq, 3.0);
  EXPECT_EQ(config.kw, 3.0);
  EXPECT_EQ(config.descend_speed, 1.0);
  EXPECT_EQ(config.descend_acceleration, 0.2);
}

TEST_F(FailsafeConfig, ARateThatIsNegativeIsRefused) {
  EXPECT_THROW(read(keys("-0.1")), hypha::ParameterError);
}

TEST_F(FailsafeConfig, APercentageOutsideZeroToOneIsRefused) {
  EXPECT_THROW(read(keys("0.015", "1.5")), hypha::ParameterError);
  EXPECT_THROW(read(keys("0.015", "-0.1")), hypha::ParameterError);
}

TEST_F(FailsafeConfig, AGainThatIsNotPositiveIsRefused) {
  EXPECT_THROW(read(keys("0.015", "0.98", "0.0")), hypha::ParameterError);
  EXPECT_THROW(read(keys("0.015", "0.98", "3.0", "-1.0")), hypha::ParameterError);
}

TEST_F(FailsafeConfig, AMissingKeyIsRefused) {
  EXPECT_THROW(read("[failsafe.throttle_output]\nthrottle_decrease_rate = 0.015\n"), hypha::ParameterError);
}

}  // namespace
