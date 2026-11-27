/* includes //{ */

#include <mrs_uav_controllers/failsafe_controller.h>

#include <hypha_log/hypha_log.h>

#include <mrs_lib/attitude_converter.h>
#include <mrs_lib/quadratic_throttle_model.h>

#include <algorithm>
#include <cmath>

HYPHA_LOG_MODULE_INIT("failsafe_controller")

//}

namespace mrs_uav_controllers
{

namespace failsafe_controller
{

using mrs_uav_managers::ControlOutput;
using mrs_uav_managers::Result;
using mrs_uav_managers::StepContext;

/* getHeadingSafely() //{ */

namespace
{

double getHeadingSafely(const geometry_msgs::Quaternion &quaternion) {

  try {
    return mrs_lib::AttitudeConverter(quaternion).getHeading();
  }
  catch (...) {
  }

  try {
    return mrs_lib::AttitudeConverter(quaternion).getYaw();
  }
  catch (...) {
  }

  return 0;
}

}  // namespace

//}

/* FailsafeControllerConfig::read() //{ */

FailsafeControllerConfig FailsafeControllerConfig::read(const hypha::ConfigView &config) {

  const auto positive = hypha::constraints::positive();

  FailsafeControllerConfig read;

  read.throttle_decrease_rate      = config.required<double>("throttle_output.throttle_decrease_rate", hypha::constraints::nonNegative());
  read.initial_throttle_percentage = config.required<double>("throttle_output.initial_throttle_percentage", hypha::constraints::range(0.0, 1.0));

  read.kq = config.required<double>("attitude_controller.gains.kp", positive);
  read.kw = config.required<double>("rate_controller.gains.kp", positive);

  read.descend_speed        = config.required<double>("velocity_output.descend_speed", hypha::constraints::finite());
  read.descend_acceleration = config.required<double>("acceleration_output.descend_acceleration", hypha::constraints::finite());

  return read;
}

//}

// --------------------------------------------------------------
// |                   controller's interface                   |
// --------------------------------------------------------------

/* FailsafeController() //{ */

FailsafeController::FailsafeController(const FailsafeControllerConfig &config, const mrs_uav_managers::ControllerContext &context)
    : context_(context),
      _descend_speed_(std::abs(config.descend_speed)),
      _descend_acceleration_(std::abs(config.descend_acceleration)),
      _kq_(config.kq),
      _kw_(config.kw),
      _throttle_decrease_rate_(config.throttle_decrease_rate),
      _initial_throttle_percentage_(config.initial_throttle_percentage) {

  // upstream looked this up in every update and returned an empty command when there was none
  const auto highest_modality = common::getHighestOuput(context_.control_output_modalities);

  if (!highest_modality) {
    throw hypha::ConfigError("the hardware API accepts no output modality");
  }

  const bool needs_model = *highest_modality == common::CONTROL_GROUP || *highest_modality == common::ACTUATORS_CMD;

  if (needs_model && !context_.detailed_model_params) {
    throw hypha::ConfigError("the highest output modality needs the detailed model parameters of the UAV, and there are none");
  }

  highest_modality_ = *highest_modality;

  HYPHA_LOG_INFO("initialized");
}

//}

/* activate() //{ */

Result FailsafeController::activate(const ControlOutput &last_control_output, const StepContext &context) {

  if (!last_control_output.control_output) {

    HYPHA_LOG_WARN("activated without getting the last controller's command");

    return {false, "activated without getting the last controller's command"};

  } else {

    // | -------------- calculate the initial heading ------------- |

    if (context.hw_api_orientation) {

      heading_setpoint_ = getHeadingSafely(context.hw_api_orientation->quaternion);

      HYPHA_LOG_INFO("activated with heading = {:.2f} rad", heading_setpoint_);

    } else {

      HYPHA_LOG_ERROR("missing orientation from HW API, activated with heading = 0 rad");

      heading_setpoint_ = 0;
    }

    double uav_mass_difference;

    if (last_control_output.diagnostics.mass_estimator) {
      uav_mass_difference = last_control_output.diagnostics.mass_difference;
    } else {
      uav_mass_difference = 0;
    }

    hover_throttle_ = _initial_throttle_percentage_ * mrs_lib::quadratic_throttle_model::forceToThrottle(context_.throttle_model,
                                                                                                         (context_.mass + uav_mass_difference) * context_.g);

    HYPHA_LOG_INFO("activated with uav_mass_difference {:.2f} kg.", uav_mass_difference);
  }

  first_iteration_ = true;

  is_active_ = true;

  return {true, "activated"};
}

//}

/* deactivate() //{ */

void FailsafeController::deactivate() {

  is_active_       = false;
  first_iteration_ = false;

  HYPHA_LOG_INFO("deactivated");
}

//}

/* onUpdateInactive() //{ */

void FailsafeController::onUpdateInactive([[maybe_unused]] const mrs_msgs::UavState &uav_state,
                                          [[maybe_unused]] const std::optional<mrs_msgs::TrackerCommand> &tracker_command, const StepContext &context) {

  last_update_time_ = context.time.now;

  first_iteration_ = false;
}

//}

/* //{ onUpdateActive() */

ControlOutput FailsafeController::onUpdateActive(const mrs_msgs::UavState &uav_state, [[maybe_unused]] const mrs_msgs::TrackerCommand &tracker_command,
                                                 const StepContext &context) {

  if (!is_active_) {
    return ControlOutput();
  }

  // | -------------------- calculate the dt -------------------- |

  double dt;

  if (first_iteration_) {
    dt               = 0.01;
    first_iteration_ = false;
  } else {
    dt = (context.time.now - last_update_time_).seconds();
  }

  last_update_time_ = context.time.now;

  hover_throttle_ -= _throttle_decrease_rate_ * dt;

  if (!std::isfinite(hover_throttle_)) {
    hover_throttle_ = 0;
    HYPHA_LOG_ERROR("NaN detected in variable 'hover_throttle', setting it to 0 and returning!!!");
  } else if (hover_throttle_ > 1.0) {
    hover_throttle_ = 1.0;
  } else if (hover_throttle_ < 0.0) {
    hover_throttle_ = 0.0;
  }

  // | --------------- prepare the control output --------------- |

  ControlOutput control_output;

  control_output.diagnostics.controller = "FailsafeController";

  // --------------------------------------------------------------
  // |                       position output                      |
  // --------------------------------------------------------------

  if (highest_modality_ == common::POSITION) {
    HYPHA_LOG_INFO_THROTTLE(1.0, "returning empty command, because we are at the position modality");
    return control_output;
  }

  // --------------------------------------------------------------
  // |                       velocity output                      |
  // --------------------------------------------------------------

  if (highest_modality_ == common::VELOCITY_HDG) {

    mrs_msgs::HwApiVelocityHdgCmd vel_cmd;

    vel_cmd.header.stamp = context.time.stamp;

    vel_cmd.velocity.x = 0;
    vel_cmd.velocity.y = 0;
    vel_cmd.velocity.z = -_descend_speed_;
    vel_cmd.heading    = heading_setpoint_;

    HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning velocity+hdg output");
    control_output.control_output = vel_cmd;
    return control_output;
  }

  if (highest_modality_ == common::VELOCITY_HDG_RATE) {

    mrs_msgs::HwApiVelocityHdgRateCmd vel_cmd;

    vel_cmd.header.stamp = context.time.stamp;

    vel_cmd.velocity.x   = 0;
    vel_cmd.velocity.y   = 0;
    vel_cmd.velocity.z   = -_descend_speed_;
    vel_cmd.heading_rate = 0.0;

    HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning velocity+hdg rate output");
    control_output.control_output = vel_cmd;
    return control_output;
  }

  // --------------------------------------------------------------
  // |                     acceleration output                    |
  // --------------------------------------------------------------

  if (highest_modality_ == common::ACCELERATION_HDG) {

    mrs_msgs::HwApiAccelerationHdgCmd acc_cmd;

    acc_cmd.header.stamp = context.time.stamp;

    acc_cmd.acceleration.x = 0;
    acc_cmd.acceleration.y = 0;
    acc_cmd.acceleration.z = -_descend_acceleration_;
    acc_cmd.heading        = heading_setpoint_;

    HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning acceleration+hdg output");
    control_output.control_output = acc_cmd;
    return control_output;
  }

  if (highest_modality_ == common::ACCELERATION_HDG_RATE) {

    mrs_msgs::HwApiAccelerationHdgRateCmd acc_cmd;

    acc_cmd.header.stamp = context.time.stamp;

    acc_cmd.acceleration.x = 0;
    acc_cmd.acceleration.y = 0;
    acc_cmd.acceleration.z = -_descend_acceleration_;
    acc_cmd.heading_rate   = 0.0;

    HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning acceleration+hdg rate output");
    control_output.control_output = acc_cmd;
    return control_output;
  }

  // --------------------------------------------------------------
  // |                       attitude output                      |
  // --------------------------------------------------------------

  mrs_msgs::HwApiAttitudeCmd attitude_cmd;

  attitude_cmd.stamp       = context.time.stamp;
  attitude_cmd.orientation = mrs_lib::AttitudeConverter(0, 0, heading_setpoint_);
  attitude_cmd.throttle    = hover_throttle_;

  if (highest_modality_ == common::ATTITUDE) {
    HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning attitude output");
    control_output.control_output = attitude_cmd;
    return control_output;
  }

  // --------------------------------------------------------------
  // |                      attitude control                      |
  // --------------------------------------------------------------

  Eigen::Vector3d attitude_rate_saturation(constraints_.roll_rate, constraints_.pitch_rate, constraints_.yaw_rate);
  Eigen::Vector3d rate_ff(0, 0, 0);
  Eigen::Vector3d Kq(_kq_, _kq_, _kq_);

  auto attitude_rate_command = common::attitudeController(uav_state, attitude_cmd, rate_ff, attitude_rate_saturation, Kq, false, context.time.stamp);

  if (highest_modality_ == common::ATTITUDE_RATE) {
    HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning attitude rate output");
    control_output.control_output = attitude_rate_command;
    return control_output;
  }

  // --------------------------------------------------------------
  // |                    attitude rate control                   |
  // --------------------------------------------------------------

  Eigen::Vector3d Kw = context_.detailed_model_params->inertia.diagonal() * _kw_;

  auto control_group_command = common::attitudeRateController(uav_state, attitude_rate_command.value(), Kw, context.time.stamp);

  if (highest_modality_ == common::CONTROL_GROUP) {
    HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning control group output");
    control_output.control_output = control_group_command;
    return control_output;
  }

  // --------------------------------------------------------------
  // |                            mixer                           |
  // --------------------------------------------------------------

  mrs_msgs::HwApiActuatorCmd actuator_cmd = common::actuatorMixer(control_group_command.value(), context_.detailed_model_params->control_group_mixer, context.time.stamp);

  HYPHA_LOG_DEBUG_THROTTLE(1.0, "returning actuators output");
  control_output.control_output = actuator_cmd;
  return control_output;
}

//}

/* getStatus() //{ */

mrs_msgs::ControllerStatus FailsafeController::getStatus() const {

  mrs_msgs::ControllerStatus controller_status;

  controller_status.active = is_active_;

  return controller_status;
}

//}

/* setConstraints() //{ */

Result FailsafeController::setConstraints(const mrs_msgs::DynamicsConstraints &constraints) {

  constraints_ = constraints;

  HYPHA_LOG_INFO("updating constraints");

  return {true, "constraints updated"};
}

//}

}  // namespace failsafe_controller

}  // namespace mrs_uav_controllers
