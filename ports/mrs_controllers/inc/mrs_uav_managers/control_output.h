#ifndef MRS_UAV_CONTROL_OUTPUT_H
#define MRS_UAV_CONTROL_OUTPUT_H

#include <Eigen/Dense>

#include <mrs_msgs/ControllerDiagnostics.h>
#include <mrs_msgs/HwApiAccelerationHdgCmd.h>
#include <mrs_msgs/HwApiAccelerationHdgRateCmd.h>
#include <mrs_msgs/HwApiActuatorCmd.h>
#include <mrs_msgs/HwApiAttitudeCmd.h>
#include <mrs_msgs/HwApiAttitudeRateCmd.h>
#include <mrs_msgs/HwApiControlGroupCmd.h>
#include <mrs_msgs/HwApiPositionCmd.h>
#include <mrs_msgs/HwApiVelocityHdgCmd.h>
#include <mrs_msgs/HwApiVelocityHdgRateCmd.h>

#include <optional>
#include <variant>

namespace mrs_uav_managers
{

/// The command for the hardware API: one of the nine control modalities, from the lowest level
/// (the motors) to the highest (a position).
using HwApiOutputVariant = std::variant<mrs_msgs::HwApiActuatorCmd, mrs_msgs::HwApiControlGroupCmd, mrs_msgs::HwApiAttitudeRateCmd, mrs_msgs::HwApiAttitudeCmd,
                                        mrs_msgs::HwApiAccelerationHdgRateCmd, mrs_msgs::HwApiAccelerationHdgCmd, mrs_msgs::HwApiVelocityHdgRateCmd,
                                        mrs_msgs::HwApiVelocityHdgCmd, mrs_msgs::HwApiPositionCmd>;

/// What a controller produced in one update: upstream's `Controller::ControlOutput`, the type that
/// trackers read (the last output of the controller) and that the manager passes to the next controller.
struct ControlOutput
{
  /// The command for the hardware API, empty when the controller gave none.
  std::optional<HwApiOutputVariant> control_output;

  /// What the controller reports about itself (name, mass estimate, disturbances, enforced constraints).
  mrs_msgs::ControllerDiagnostics diagnostics;

  /// Desired orientation is used for checking the orientation control error.
  /// This variable is optional, fill it in if you know it.
  std::optional<Eigen::Quaterniond> desired_orientation;

  /// Desired unbiased acceleration is used by the MRS odometry as control input.
  /// This variable is optional, fill it in if you know it.
  std::optional<Eigen::Vector3d> desired_unbiased_acceleration;

  /// Desired heading rate caused by the controllers control action.
  /// This variable is optional, fill it in if you know it.
  std::optional<double> desired_heading_rate;
};

}  // namespace mrs_uav_managers

#endif
