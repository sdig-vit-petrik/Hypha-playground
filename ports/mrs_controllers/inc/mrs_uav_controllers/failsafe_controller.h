#ifndef MRS_UAV_CONTROLLERS_FAILSAFE_CONTROLLER_H
#define MRS_UAV_CONTROLLERS_FAILSAFE_CONTROLLER_H

#include <hypha/config.h>

#include <mrs_uav_controllers/common.h>
#include <mrs_uav_managers/controller.h>

namespace mrs_uav_controllers
{

namespace failsafe_controller
{

/// The parameters of upstream's `config/*/failsafe_controller.yaml`: the table `[mrs_uav_controllers.failsafe_controller]`.
struct FailsafeControllerConfig
{
  double throttle_decrease_rate;       // [1/s]       throttle_output.throttle_decrease_rate
  double initial_throttle_percentage;  // [-]         throttle_output.initial_throttle_percentage, of the nominal throttle plus the estimated offset

  double kq;  // attitude_controller.gains.kp
  double kw;  // rate_controller.gains.kp, times the inertia of the UAV

  double descend_speed;         // [m/s]      velocity_output.descend_speed
  double descend_acceleration;  // [m/s^2]    acceleration_output.descend_acceleration

  /// Reads the table `config` points at; a missing, mistyped or out-of-range value throws hypha::ParameterError.
  static FailsafeControllerConfig read(const hypha::ConfigView &config);
};

/// Lets the UAV down: the throttle goes down at a constant rate from a little below hover, the
/// attitude stays level at the heading the UAV had when the controller took over. In the highest
/// modality the hardware API accepts it commands a descent at a constant speed or acceleration instead.
///
/// The controller the control manager activates when the state estimate disappears or the active
/// controller fails. It needs the orientation of the hardware API for the heading (StepContext) and the
/// constraints of the UAV (setConstraints()) for the limit of the attitude rate: until it has them it
/// commands no rotation, as upstream's did.
class FailsafeController : public mrs_uav_managers::Controller {
public:
  /// @throws hypha::ConfigError when the modality it would command needs the detailed model of the UAV and the context has none.
  FailsafeController(const FailsafeControllerConfig &config, const mrs_uav_managers::ControllerContext &context);

  mrs_uav_managers::Result activate(const mrs_uav_managers::ControlOutput &last_control_output, const mrs_uav_managers::StepContext &context) override;
  void                     deactivate() override;

  mrs_msgs::ControllerStatus getStatus() const override;

  mrs_uav_managers::Result setConstraints(const mrs_msgs::DynamicsConstraints &constraints) override;

protected:
  void onUpdateInactive(const mrs_msgs::UavState &uav_state, const std::optional<mrs_msgs::TrackerCommand> &tracker_command,
                        const mrs_uav_managers::StepContext &context) override;

  mrs_uav_managers::ControlOutput onUpdateActive(const mrs_msgs::UavState &uav_state, const mrs_msgs::TrackerCommand &tracker_command,
                                                 const mrs_uav_managers::StepContext &context) override;

private:
  bool is_active_ = false;

  mrs_uav_managers::ControllerContext context_;

  // | ----------------------- parameters ----------------------- |

  double _descend_speed_;
  double _descend_acceleration_;

  double _kq_;
  double _kw_;

  // | --------------------- throttle control --------------------- |

  double hover_throttle_ = 0;

  double _throttle_decrease_rate_;
  double _initial_throttle_percentage_;

  // | ----------------------- yaw control ---------------------- |

  double heading_setpoint_ = 0;

  // | ------------------ activation and output ----------------- |

  hypha::Time last_update_time_;
  bool        first_iteration_ = true;

  // the highest modality of the hardware API, the one this controller commands
  mrs_uav_controllers::common::CONTROL_OUTPUT highest_modality_;

  // | ----------------------- constraints ---------------------- |

  mrs_msgs::DynamicsConstraints constraints_;
};

}  // namespace failsafe_controller

}  // namespace mrs_uav_controllers

#endif
