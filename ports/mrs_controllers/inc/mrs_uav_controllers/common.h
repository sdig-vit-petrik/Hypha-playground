#ifndef MRS_UAV_CONTROLLERS_COMMON_H
#define MRS_UAV_CONTROLLERS_COMMON_H

#include <Eigen/Eigen>  // hypha port: Eigen3::Eigen puts include/eigen3 on the path
#include <mrs_uav_managers/control_output.h>      // hypha port: the output type and the modalities are headers of their own,
#include <mrs_uav_managers/controller_context.h>  // not the types of the ROS manager's handlers
#include <mrs_lib/attitude_converter.h>

#include <mrs_msgs/UavState.h>  // hypha port: roscpp and the manager headers brought it in
#include <hypha_msgs/ros_time.h>  // hypha port: the stamp of the commands is given, upstream read the clock of ROS

#include <optional>

namespace mrs_uav_controllers
{

namespace common
{

enum CONTROL_OUTPUT
{
  ACTUATORS_CMD,
  CONTROL_GROUP,
  ATTITUDE_RATE,
  ATTITUDE,
  ACCELERATION_HDG_RATE,
  ACCELERATION_HDG,
  VELOCITY_HDG_RATE,
  VELOCITY_HDG,
  POSITION
};

Eigen::Vector3d orientationError(const Eigen::Matrix3d& R, const Eigen::Matrix3d& Rd);

std::optional<CONTROL_OUTPUT> getLowestOuput(const mrs_uav_managers::ControlOutputModalities& outputs);

std::optional<CONTROL_OUTPUT> getHighestOuput(const mrs_uav_managers::ControlOutputModalities& outputs);

std::optional<mrs_msgs::HwApiAttitudeRateCmd> attitudeController(const mrs_msgs::UavState& uav_state, const mrs_msgs::HwApiAttitudeCmd& reference,
                                                                 const Eigen::Vector3d& ff_rate, const Eigen::Vector3d& rate_saturation,
                                                                 const Eigen::Vector3d& gains, const bool& parasitic_heading_rate_compensation,
                                                                 const hypha_msgs::RosTime& stamp);

std::optional<mrs_msgs::HwApiControlGroupCmd> attitudeRateController(const mrs_msgs::UavState& uav_state, const mrs_msgs::HwApiAttitudeRateCmd& reference,
                                                                     const Eigen::Vector3d& gains, const hypha_msgs::RosTime& stamp);


mrs_msgs::HwApiActuatorCmd actuatorMixer(const mrs_msgs::HwApiControlGroupCmd& ctrl_group_cmd, const Eigen::MatrixXd& mixer, const hypha_msgs::RosTime& stamp);

/* throttle extraction //{ */

std::optional<double> extractThrottle(const mrs_uav_managers::ControlOutput& control_output);

struct HwApiCmdExtractThrottleVisitor
{
  std::optional<double> operator()(const mrs_msgs::HwApiActuatorCmd& msg) {

    double throttle = 0;

    if (msg.motors.size() == 0) {
      return std::nullopt;
    }

    throttle = 0;

    for (size_t i = 0; i < msg.motors.size(); i++) {
      throttle += msg.motors[i];
    };

    throttle /= msg.motors.size();

    return throttle;
  }
  std::optional<double> operator()(const mrs_msgs::HwApiControlGroupCmd& msg) {
    return msg.throttle;
  }
  std::optional<double> operator()(const mrs_msgs::HwApiAttitudeCmd& msg) {
    return msg.throttle;
  }
  std::optional<double> operator()(const mrs_msgs::HwApiAttitudeRateCmd& msg) {
    return msg.throttle;
  }
  std::optional<double> operator()([[maybe_unused]] const mrs_msgs::HwApiAccelerationHdgRateCmd& msg) {
    return std::nullopt;
  }
  std::optional<double> operator()([[maybe_unused]] const mrs_msgs::HwApiAccelerationHdgCmd& msg) {
    return std::nullopt;
  }
  std::optional<double> operator()([[maybe_unused]] const mrs_msgs::HwApiVelocityHdgRateCmd& msg) {
    return std::nullopt;
  }
  std::optional<double> operator()([[maybe_unused]] const mrs_msgs::HwApiVelocityHdgCmd& msg) {
    return std::nullopt;
  }
  std::optional<double> operator()([[maybe_unused]] const mrs_msgs::HwApiPositionCmd& msg) {
    return std::nullopt;
  }
};

//}

}  // namespace common

}  // namespace mrs_uav_controllers

#endif  // MRS_UAV_CONTROLLERS_COMMON_H
