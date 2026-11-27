#ifndef MRS_UAV_CONTROL_OUTPUT_H
#define MRS_UAV_CONTROL_OUTPUT_H

#include <Eigen/Dense>

#include <optional>

namespace mrs_uav_managers
{

/// What the active controller produced in its last update: the part of upstream's
/// `Controller::ControlOutput` that a tracker may read. The hardware command (a variant of the
/// nine `HwApi*Cmd` messages) and the controller's diagnostics are added by the controller port,
/// which owns them; no tracker of this port reads any field.
struct ControlOutput
{
  /// Desired orientation is used for checking the orientation control error.
  std::optional<Eigen::Quaterniond> desired_orientation;

  /// Desired unbiased acceleration is used by the MRS odometry as control input.
  std::optional<Eigen::Vector3d> desired_unbiased_acceleration;

  /// Desired heading rate caused by the controllers control action.
  std::optional<double> desired_heading_rate;
};

}  // namespace mrs_uav_managers

#endif
