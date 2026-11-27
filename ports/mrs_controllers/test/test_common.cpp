// The helpers the controllers share (upstream's controllers common.cpp): the modalities, the throttle
// of an output, the orientation error, the attitude and rate controllers and the mixer, with numbers worked
// out by hand.

#include "controller_rig.h"

#include <mrs_uav_controllers/common.h>

#include <gtest/gtest.h>

#include <cmath>

namespace {

namespace common = mrs_uav_controllers::common;
using mrs_uav_managers::ControlOutput;
using mrs_uav_managers::ControlOutputModalities;

// | ---------------------------- modalities ---------------------------- |

TEST(CommonModalities, NoneHasNoLowestAndNoHighest) {

  EXPECT_FALSE(common::getLowestOuput(ControlOutputModalities{}).has_value());
  EXPECT_FALSE(common::getHighestOuput(ControlOutputModalities{}).has_value());
}

TEST(CommonModalities, TheHighestAndTheLowestOfAllNineAreThePositionAndTheActuators) {

  ControlOutputModalities all;
  all.actuators = all.control_group = all.attitude_rate = all.attitude = all.acceleration_hdg_rate = all.acceleration_hdg = all.velocity_hdg_rate =
      all.velocity_hdg = all.position = true;

  EXPECT_EQ(common::getHighestOuput(all), common::POSITION);
  EXPECT_EQ(common::getLowestOuput(all), common::ACTUATORS_CMD);
}

TEST(CommonModalities, EachOneAloneIsBothTheLowestAndTheHighest) {

  const std::pair<bool ControlOutputModalities::*, common::CONTROL_OUTPUT> all[] = {
      {&ControlOutputModalities::actuators, common::ACTUATORS_CMD},
      {&ControlOutputModalities::control_group, common::CONTROL_GROUP},
      {&ControlOutputModalities::attitude_rate, common::ATTITUDE_RATE},
      {&ControlOutputModalities::attitude, common::ATTITUDE},
      {&ControlOutputModalities::acceleration_hdg_rate, common::ACCELERATION_HDG_RATE},
      {&ControlOutputModalities::acceleration_hdg, common::ACCELERATION_HDG},
      {&ControlOutputModalities::velocity_hdg_rate, common::VELOCITY_HDG_RATE},
      {&ControlOutputModalities::velocity_hdg, common::VELOCITY_HDG},
      {&ControlOutputModalities::position, common::POSITION}};

  for (const auto &[flag, expected] : all) {
    ControlOutputModalities modalities;
    modalities.*flag = true;
    EXPECT_EQ(common::getHighestOuput(modalities), expected);
    EXPECT_EQ(common::getLowestOuput(modalities), expected);
  }
}

TEST(CommonModalities, TheOrderOfTheHighestIsPositionVelocityAccelerationAttitudeRateGroupActuators) {

  ControlOutputModalities modalities;
  modalities.attitude_rate = modalities.control_group = true;
  EXPECT_EQ(common::getHighestOuput(modalities), common::ATTITUDE_RATE);
  EXPECT_EQ(common::getLowestOuput(modalities), common::CONTROL_GROUP);

  modalities.acceleration_hdg = true;
  EXPECT_EQ(common::getHighestOuput(modalities), common::ACCELERATION_HDG);

  modalities.velocity_hdg_rate = true;
  EXPECT_EQ(common::getHighestOuput(modalities), common::VELOCITY_HDG_RATE);
}

// | ----------------------- the throttle of an output ----------------------- |

TEST(CommonThrottle, IsReadFromEveryModalityThatHasOne) {

  mrs_msgs::HwApiAttitudeRateCmd rate;
  rate.throttle = 0.4;
  mrs_msgs::HwApiAttitudeCmd attitude;
  attitude.throttle = 0.5;
  mrs_msgs::HwApiControlGroupCmd group;
  group.throttle = 0.6f;
  mrs_msgs::HwApiActuatorCmd actuators;
  actuators.motors = {0.2f, 0.4f, 0.6f, 0.8f};

  ControlOutput output;

  output.control_output = rate;
  EXPECT_EQ(common::extractThrottle(output), 0.4);
  output.control_output = attitude;
  EXPECT_EQ(common::extractThrottle(output), 0.5);
  output.control_output = group;
  EXPECT_NEAR(*common::extractThrottle(output), 0.6, 1e-6);
  output.control_output = actuators;
  EXPECT_NEAR(*common::extractThrottle(output), 0.5, 1e-6);  // the mean of the motors
}

TEST(CommonThrottle, IsNotThereWithoutAnOutputOrInTheHighModalities) {

  ControlOutput output;
  EXPECT_FALSE(common::extractThrottle(output).has_value());

  output.control_output = mrs_msgs::HwApiActuatorCmd{};  // no motors
  EXPECT_FALSE(common::extractThrottle(output).has_value());

  output.control_output = mrs_msgs::HwApiVelocityHdgCmd{};
  EXPECT_FALSE(common::extractThrottle(output).has_value());
  output.control_output = mrs_msgs::HwApiVelocityHdgRateCmd{};
  EXPECT_FALSE(common::extractThrottle(output).has_value());
  output.control_output = mrs_msgs::HwApiAccelerationHdgCmd{};
  EXPECT_FALSE(common::extractThrottle(output).has_value());
  output.control_output = mrs_msgs::HwApiAccelerationHdgRateCmd{};
  EXPECT_FALSE(common::extractThrottle(output).has_value());
  output.control_output = mrs_msgs::HwApiPositionCmd{};
  EXPECT_FALSE(common::extractThrottle(output).has_value());
}

// | ----------------------- orientation error ----------------------- |

TEST(CommonOrientationError, IsZeroForEqualAndTheSineOfARotationAboutOneAxis) {

  const Eigen::Matrix3d level = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d rolled(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()));
  const Eigen::Matrix3d yawed(Eigen::AngleAxisd(-0.7, Eigen::Vector3d::UnitZ()));

  EXPECT_NEAR(common::orientationError(level, level).norm(), 0.0, 1e-15);

  // the desired orientation is the second argument; a body rolled by 0.4 from it has the error (-sin 0.4, 0, 0)
  const Eigen::Vector3d roll_error = common::orientationError(rolled, level);
  EXPECT_NEAR(roll_error.x(), -std::sin(0.4), 1e-12);
  EXPECT_NEAR(roll_error.y(), 0.0, 1e-12);
  EXPECT_NEAR(roll_error.z(), 0.0, 1e-12);

  EXPECT_NEAR(common::orientationError(yawed, level).z(), std::sin(0.7), 1e-12);
}

// | ------------------------- attitude controller ------------------------- |

TEST(CommonAttitudeController, GivesTheGainTimesTheErrorPlusTheFeedForwardLimitedPerAxis) {

  mrs_msgs::HwApiAttitudeCmd reference;
  reference.orientation = rig::quaternion(0, 0, 0);
  reference.throttle    = 0.42;

  const auto stamp   = rig::stepAt(rig::kStart).stamp;
  const auto command = common::attitudeController(rig::stateOf(0.2, 0, 0), reference, Eigen::Vector3d(0.1, 0, 0), Eigen::Vector3d(10, 10, 10),
                                                   Eigen::Vector3d(2, 3, 4), false, stamp);

  ASSERT_TRUE(command.has_value());
  EXPECT_NEAR(command->body_rate.x, 2.0 * -std::sin(0.2) + 0.1, 1e-12);
  EXPECT_EQ(command->throttle, 0.42);
  EXPECT_EQ(command->stamp, stamp);

  const auto limited = common::attitudeController(rig::stateOf(0.2, 0, 0), reference, Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0.25, 10, 10),
                                                   Eigen::Vector3d(2, 3, 4), false, stamp);
  EXPECT_EQ(limited->body_rate.x, -0.25);
}

TEST(CommonAttitudeController, TheParasiticHeadingRateCompensationChangesTheYawRateOfATiltedUav) {

  mrs_msgs::HwApiAttitudeCmd reference;
  reference.orientation = rig::quaternion(0, 0, 0);

  // rolled: a pitch rate of the body moves its x axis sideways in the world and turns the heading
  const auto state = rig::stateOf(0.5, 0.0, 0.0);
  const auto plain = common::attitudeController(state, reference, Eigen::Vector3d(0, 0.8, 0), Eigen::Vector3d(10, 10, 10), Eigen::Vector3d(1, 1, 1), false,
                                                rig::stepAt(0).stamp);
  const auto compensated = common::attitudeController(state, reference, Eigen::Vector3d(0, 0.8, 0), Eigen::Vector3d(10, 10, 10), Eigen::Vector3d(1, 1, 1), true,
                                                      rig::stepAt(0).stamp);

  EXPECT_EQ(plain->body_rate.y, compensated->body_rate.y);
  EXPECT_NE(plain->body_rate.z, compensated->body_rate.z);
}

// | ----------------------- attitude rate controller ----------------------- |

TEST(CommonRateController, GivesTheRateErrorTimesTheGainsAndPassesTheThrottle) {

  mrs_msgs::HwApiAttitudeRateCmd reference;
  reference.body_rate.x = 1.0;
  reference.body_rate.y = -1.0;
  reference.body_rate.z = 0.5;
  reference.throttle    = 0.3;

  mrs_msgs::UavState state = rig::stateOf(0, 0, 0);
  state.velocity.angular.x = 0.5;
  state.velocity.angular.y = 0.5;
  state.velocity.angular.z = 0.5;

  const auto command = common::attitudeRateController(state, reference, Eigen::Vector3d(2, 4, 8), rig::stepAt(rig::kStart).stamp);

  ASSERT_TRUE(command.has_value());
  EXPECT_NEAR(command->roll, 1.0, 1e-6);
  EXPECT_NEAR(command->pitch, -6.0, 1e-6);
  EXPECT_NEAR(command->yaw, 0.0, 1e-6);
  EXPECT_NEAR(command->throttle, 0.3, 1e-6);
}

// | ----------------------------- the mixer ----------------------------- |

mrs_msgs::HwApiControlGroupCmd group(double roll, double pitch, double yaw, double throttle) {
  mrs_msgs::HwApiControlGroupCmd cmd;
  cmd.roll     = static_cast<float>(roll);
  cmd.pitch    = static_cast<float>(pitch);
  cmd.yaw      = static_cast<float>(yaw);
  cmd.throttle = static_cast<float>(throttle);
  return cmd;
}

TEST(CommonMixer, MixesTheControlGroupIntoTheMotors) {

  const auto motors = common::actuatorMixer(group(0.1, 0.0, 0.0, 0.5), test_model::controlGroupMixer(), rig::stepAt(rig::kStart).stamp).motors;

  ASSERT_EQ(motors.size(), 4U);
  EXPECT_NEAR(motors[0], 0.5 + 0.025, 1e-6);
  EXPECT_NEAR(motors[1], 0.5 - 0.025, 1e-6);
  EXPECT_NEAR(motors[2], 0.5 + 0.025, 1e-6);
  EXPECT_NEAR(motors[3], 0.5 - 0.025, 1e-6);
}

TEST(CommonMixer, ShiftsAllMotorsUpWhenOneWouldBeNegative) {

  // roll 1: 0.1 + (0.25, -0.25, 0.25, -0.25) = (0.35, -0.15, 0.35, -0.15), shifted by 0.15
  const auto motors = common::actuatorMixer(group(1.0, 0.0, 0.0, 0.1), test_model::controlGroupMixer(), rig::stepAt(0).stamp).motors;

  EXPECT_NEAR(motors[0], 0.5, 1e-6);
  EXPECT_NEAR(motors[1], 0.0, 1e-6);
  EXPECT_NEAR(motors[2], 0.5, 1e-6);
  EXPECT_NEAR(motors[3], 0.0, 1e-6);
}

TEST(CommonMixer, ScalesTheRotationDownToKeepTheThrottleWhenOneMotorWouldBeOverFull) {

  // roll 4, throttle 0.1: (1.1, -0.9, 1.1, -0.9) -> (2.0, 0, 2.0, 0), mean 1.0, scaled by the throttle over the mean: the action 4 / 10 = 0.4
  const auto motors = common::actuatorMixer(group(4.0, 0.0, 0.0, 0.1), test_model::controlGroupMixer(), rig::stepAt(0).stamp).motors;

  EXPECT_NEAR(motors[0], 0.2, 1e-6);
  EXPECT_NEAR(motors[1], 0.0, 1e-6);
  EXPECT_NEAR(motors[2], 0.2, 1e-6);
  EXPECT_NEAR(motors[3], 0.0, 1e-6);
}

TEST(CommonMixer, ScalesTheMotorsToTheFullestOneWhenThereIsNoThrottleToKeep) {

  // roll 4, throttle 0.005: (1.005, -0.995, ...) -> (2.0, 0, 2.0, 0) -> divided by the maximum
  const auto motors = common::actuatorMixer(group(4.0, 0.0, 0.0, 0.005), test_model::controlGroupMixer(), rig::stepAt(0).stamp).motors;

  EXPECT_NEAR(motors[0], 1.0, 1e-6);
  EXPECT_NEAR(motors[1], 0.0, 1e-6);
  EXPECT_NEAR(motors[2], 1.0, 1e-6);
  EXPECT_NEAR(motors[3], 0.0, 1e-6);
}

}  // namespace
