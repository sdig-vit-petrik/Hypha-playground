#ifndef MRS_UAV_CONTROLLER_CONTEXT_H
#define MRS_UAV_CONTROLLER_CONTEXT_H

#include <hypha/config.h>

#include <mrs_lib/quadratic_throttle_model.h>

#include <Eigen/Dense>

#include <optional>

namespace mrs_uav_managers
{

/// The command modalities the hardware API accepts (`hw_api/capabilities` upstream), from the lowest level to the highest.
struct ControlOutputModalities
{
  bool actuators             = false;
  bool control_group         = false;
  bool attitude_rate         = false;
  bool attitude              = false;
  bool acceleration_hdg_rate = false;
  bool acceleration_hdg      = false;
  bool velocity_hdg_rate     = false;
  bool velocity_hdg          = false;
  bool position              = false;
};

/// The model of the UAV a controller needs for the two lowest modalities (control group and actuators).
struct DetailedModelParams
{
  Eigen::MatrixXd control_group_mixer;
  Eigen::MatrixXd force_torque_mixer;
  Eigen::Matrix3d inertia;
  double          prop_radius;
  double          arm_length;
  double          body_height;
};

/// What the control manager knows of the UAV and gives to every controller when it builds it: the
/// part of upstream's `CommonHandlers_t` that the controllers read. The handles of the ROS manager
/// that remain (the safety area, the scope timer, the node handle, the UAV name for topic names)
/// are not here, and the transformer, which exists only in a step, is a member of StepContext.
struct ControllerContext
{
  /// The nominal mass of the UAV [kg]. Upstream's `getMass()` added the estimated mass difference of the last control output; a controller adds it itself.
  double mass;

  /// The gravitational acceleration [m/s^2].
  double g;

  /// The throttle needed for a force, per UAV.
  mrs_lib::quadratic_throttle_model::motor_params_t throttle_model;

  /// Empty when the host has none; a controller that needs it for its modality refuses to be built.
  std::optional<DetailedModelParams> detailed_model_params;

  /// The modalities of the hardware API.
  ControlOutputModalities control_output_modalities;

  /// Reads the keys of the control manager's parameter file that upstream loaded into the common handlers: `uav_mass`, `g`,
  /// the table `motor_params` (`a`, `b`, `n_motors` and `c`, which selects the full quadratic model) and the table
  /// `hw_api_inputs` (a bool for each modality). A missing, mistyped or out-of-range value throws hypha::ParameterError;
  /// no modality at all throws hypha::ConfigError. `detailed_model_params` is left empty.
  static ControllerContext read(const hypha::ConfigView &config);
};

}  // namespace mrs_uav_managers

#endif
