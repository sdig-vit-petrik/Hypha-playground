#include <mrs_uav_controllers/common.h>

#include <hypha_log/hypha_log.h>

#include <cmath>

HYPHA_LOG_MODULE_INIT("common")

namespace mrs_uav_controllers
{

namespace common
{

/* orientationError() //{ */

Eigen::Vector3d orientationError(const Eigen::Matrix3d& R, const Eigen::Matrix3d& Rd) {

  // orientation error
  Eigen::Matrix3d R_error = 0.5 * (Rd.transpose() * R - R.transpose() * Rd);

  // vectorize the orientation error
  // clang-format off
    Eigen::Vector3d R_error_vec;
    R_error_vec << (R_error(1, 2) - R_error(2, 1)) / 2.0,
                   (R_error(2, 0) - R_error(0, 2)) / 2.0,
                   (R_error(0, 1) - R_error(1, 0)) / 2.0;
  // clang-format on

  return R_error_vec;
}

//}

/* getLowestOutput() //{ */

std::optional<CONTROL_OUTPUT> getLowestOuput(const mrs_uav_managers::ControlOutputModalities& outputs) {

  if (outputs.actuators) {
    return ACTUATORS_CMD;
  }

  if (outputs.control_group) {
    return CONTROL_GROUP;
  }

  if (outputs.attitude_rate) {
    return ATTITUDE_RATE;
  }

  if (outputs.attitude) {
    return ATTITUDE;
  }

  if (outputs.acceleration_hdg_rate) {
    return ACCELERATION_HDG_RATE;
  }

  if (outputs.acceleration_hdg) {
    return ACCELERATION_HDG;
  }

  if (outputs.velocity_hdg_rate) {
    return VELOCITY_HDG_RATE;
  }

  if (outputs.velocity_hdg) {
    return VELOCITY_HDG;
  }

  if (outputs.position) {
    return POSITION;
  }

  return {};
}

//}

/* getHighestOutput() //{ */

std::optional<CONTROL_OUTPUT> getHighestOuput(const mrs_uav_managers::ControlOutputModalities& outputs) {

  if (outputs.position) {
    return POSITION;
  }

  if (outputs.velocity_hdg) {
    return VELOCITY_HDG;
  }

  if (outputs.velocity_hdg_rate) {
    return VELOCITY_HDG_RATE;
  }

  if (outputs.acceleration_hdg) {
    return ACCELERATION_HDG;
  }

  if (outputs.acceleration_hdg_rate) {
    return ACCELERATION_HDG_RATE;
  }

  if (outputs.attitude) {
    return ATTITUDE;
  }

  if (outputs.attitude_rate) {
    return ATTITUDE_RATE;
  }

  if (outputs.control_group) {
    return CONTROL_GROUP;
  }

  if (outputs.actuators) {
    return ACTUATORS_CMD;
  }

  return {};
}

//}

/* extractThrottle() //{ */

std::optional<double> extractThrottle(const mrs_uav_managers::ControlOutput& control_output) {

  if (!control_output.control_output) {
    return {};
  }

  return std::visit(HwApiCmdExtractThrottleVisitor(), control_output.control_output.value());
}

//}

/* attitudeController() //{ */

std::optional<mrs_msgs::HwApiAttitudeRateCmd> attitudeController(const mrs_msgs::UavState& uav_state, const mrs_msgs::HwApiAttitudeCmd& reference,
                                                                 const Eigen::Vector3d& ff_rate, const Eigen::Vector3d& rate_saturation,
                                                                 const Eigen::Vector3d& gains, const bool& parasitic_heading_rate_compensation,
                                                                 const hypha_msgs::RosTime& stamp) {

  Eigen::Matrix3d R  = mrs_lib::AttitudeConverter(uav_state.pose.orientation);
  Eigen::Matrix3d Rd = mrs_lib::AttitudeConverter(reference.orientation);

  // calculate the orientation error
  Eigen::Vector3d E = common::orientationError(R, Rd);

  Eigen::Vector3d rate_feedback = gains.array() * E.array() + ff_rate.array();

  // | ----------- parasitic heading rate compensation ---------- |

  if (parasitic_heading_rate_compensation) {

    HYPHA_LOG_DEBUG_THROTTLE(1.0, "[AttitudeController]: parasitic heading rate compensation enabled");

    // compensate for the parasitic heading rate created by the desired pitch and roll rate
    Eigen::Vector3d rp_heading_rate_compensation(0, 0, 0);

    Eigen::Vector3d q_feedback_yawless = rate_feedback;
    q_feedback_yawless(2)              = 0;  // nullyfy the effect of the original yaw feedback

    double parasitic_heading_rate = 0;

    try {
      parasitic_heading_rate = mrs_lib::AttitudeConverter(uav_state.pose.orientation).getHeadingRate(q_feedback_yawless);
    }
    catch (...) {
      HYPHA_LOG_ERROR("[AttitudeController]: exception caught while calculating the parasitic heading rate!");
    }

    try {
      rp_heading_rate_compensation(2) = mrs_lib::AttitudeConverter(uav_state.pose.orientation).getYawRateIntrinsic(-parasitic_heading_rate);
    }
    catch (...) {
      HYPHA_LOG_ERROR("[AttitudeController]: exception caught while calculating the parasitic heading rate compensation!");
    }

    rate_feedback += rp_heading_rate_compensation;
  }

  // | --------------- saturate the attitude rate --------------- |

  if (rate_feedback(0) > rate_saturation(0)) {
    rate_feedback(0) = rate_saturation(0);
  } else if (rate_feedback(0) < -rate_saturation(0)) {
    rate_feedback(0) = -rate_saturation(0);
  }

  if (rate_feedback(1) > rate_saturation(1)) {
    rate_feedback(1) = rate_saturation(1);
  } else if (rate_feedback(1) < -rate_saturation(1)) {
    rate_feedback(1) = -rate_saturation(1);
  }

  if (rate_feedback(2) > rate_saturation(2)) {
    rate_feedback(2) = rate_saturation(2);
  } else if (rate_feedback(2) < -rate_saturation(2)) {
    rate_feedback(2) = -rate_saturation(2);
  }

  // | ------------ fill in the attitude rate command ----------- |

  mrs_msgs::HwApiAttitudeRateCmd cmd;

  cmd.stamp = stamp;

  cmd.body_rate.x = rate_feedback(0);
  cmd.body_rate.y = rate_feedback(1);
  cmd.body_rate.z = rate_feedback(2);

  cmd.throttle = reference.throttle;

  return cmd;
}

//}

/* attitudeRateController() //{ */

std::optional<mrs_msgs::HwApiControlGroupCmd> attitudeRateController(const mrs_msgs::UavState& uav_state, const mrs_msgs::HwApiAttitudeRateCmd& reference,
                                                                     const Eigen::Vector3d& gains, const hypha_msgs::RosTime& stamp) {

  Eigen::Vector3d des_rate(reference.body_rate.x, reference.body_rate.y, reference.body_rate.z);
  Eigen::Vector3d cur_rate(uav_state.velocity.angular.x, uav_state.velocity.angular.y, uav_state.velocity.angular.z);

  Eigen::Vector3d ctrl_group_action = (des_rate - cur_rate).array() * gains.array();

  mrs_msgs::HwApiControlGroupCmd cmd;

  cmd.stamp = stamp;

  cmd.throttle = reference.throttle;

  cmd.roll  = ctrl_group_action(0);
  cmd.pitch = ctrl_group_action(1);
  cmd.yaw   = ctrl_group_action(2);

  return {cmd};
}

//}

/* actuatorMixer() //{ */

mrs_msgs::HwApiActuatorCmd actuatorMixer(const mrs_msgs::HwApiControlGroupCmd& ctrl_group_cmd, const Eigen::MatrixXd& mixer, const hypha_msgs::RosTime& stamp) {

  Eigen::Vector4d ctrl_group(ctrl_group_cmd.roll, ctrl_group_cmd.pitch, ctrl_group_cmd.yaw, ctrl_group_cmd.throttle);

  Eigen::VectorXd motors = mixer * ctrl_group;

  double min = motors.minCoeff();

  if (min < 0.0) {
    motors.array() += abs(min);
  }

  double max = motors.maxCoeff();

  if (max > 1.0) {

    if (ctrl_group_cmd.throttle > 1e-2) {

      // scale down roll/pitch/yaw actions to maintain desired throttle
      for (int i = 0; i < 3; i++) {
        ctrl_group(i) = ctrl_group(i) / (motors.mean() / ctrl_group_cmd.throttle);
      }

      motors = mixer * ctrl_group;

    } else {
      motors /= max;
    }
  }

  // | --------------------- fill in the msg -------------------- |

  mrs_msgs::HwApiActuatorCmd actuator_msg;

  actuator_msg.stamp = stamp;

  for (int i = 0; i < motors.size(); i++) {
    actuator_msg.motors.push_back(motors(i));
  }

  return actuator_msg;
}

//}

}  // namespace common

}  // namespace mrs_uav_controllers
