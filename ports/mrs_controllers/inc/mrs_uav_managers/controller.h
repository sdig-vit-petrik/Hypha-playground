#ifndef MRS_UAV_CONTROLLER_H
#define MRS_UAV_CONTROLLER_H

/* includes //{ */

#include <mrs_msgs/ControllerStatus.h>
#include <mrs_msgs/DynamicsConstraints.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>

#include <mrs_uav_managers/control_output.h>
#include <mrs_uav_managers/controller_context.h>
#include <mrs_uav_managers/result.h>
#include <mrs_uav_managers/step_context.h>
#include <mrs_uav_managers/ticker.h>

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

//}

namespace mrs_uav_managers
{

/// A controller turns the command of the active tracker into the command for the hardware API.
///
/// A plugin is a plain class, the twin of the Tracker: the control manager owns one object of each
/// controller named in its parameter file and calls it from its own step, on one thread. A controller
/// has no thread, no timer, no mutex and no port of its own. It is built from its typed configuration
/// and the ControllerContext (the constructor throws hypha::ParameterError for a value it refuses and
/// hypha::ConfigError for a context it cannot work with) and needs nothing else of its host; the
/// clock and what the host has read from the hardware API arrive with every call in a StepContext.
///
/// The contract of the host, which a controller may rely on:
///  - updateInactive() or updateActive() is called with every state estimate, for every controller:
///    the active controller with the command of the tracker, the others without it. It is called also
///    before the first activation and while no tracker has a command (the controller keeps what it
///    needs of the state, as upstream's updateInactive() did).
///  - the time of the calls never goes back (they throw std::logic_error when it does).
///  - activate() is given the last output of the controller that was active (initial conditions).
///
/// Of the commands, a controller implements those it supports; the others answer "not implemented".
///
/// The timer of upstream's controllers (a ROS timer at their own rate) is the one entry of the base
/// class, as in the Tracker: a controller that has one gives its period to the constructor and
/// implements onLoop(); both updates run onLoop() once for each period that has passed, and only then
/// call onUpdateInactive() or onUpdateActive().
class Controller {

public:
  virtual ~Controller() = default;

  /**
   * @brief It is called before the controller output will be required and used. Should not take much time (within miliseconds).
   *
   * @param last_control_output the last command produced by the last active controller. Should be used as an initial condition, e.g., for re-initializing
   * integrators and estimators.
   * @param context the step in which the controller is activated
   *
   * @return success, or the reason the controller can not take over
   */
  virtual Result activate(const ControlOutput &last_control_output, const StepContext &context) = 0;

  /**
   * @brief is called when this controller's output is no longer needed. However, it can be activated later.
   */
  virtual void deactivate() = 0;

  /**
   * @brief It may be called to reset the controllers disturbance estimators.
   */
  virtual void resetDisturbanceEstimators() {
  }

  /**
   * @brief This method is called in the main feedback control loop when your controller is NOT active. You can use this to validate your results without endangering the drone.
   *        The method is called even before the flight with just the uav_state being supplied.
   *
   *        It runs the loop of the controller (onLoop(), once for each of its periods that has passed since the previous call) and then onUpdateInactive().
   *
   * @param uav_state current estimated state of the UAV dynamics
   * @param tracker_command current required control reference (is optional)
   * @param context the step: its time and what the host read from the hardware API
   */
  void updateInactive(const mrs_msgs::UavState &uav_state, const std::optional<mrs_msgs::TrackerCommand> &tracker_command, const StepContext &context) {

    beginUpdate(context);

    onUpdateInactive(uav_state, tracker_command, context);
  }

  /**
   * @brief This method is called in the main feedback control loop when your controller IS active and when it is supposed to produce a control output.
   *
   *        It runs the loop of the controller (onLoop(), once for each of its periods that has passed since the previous call) and then onUpdateActive().
   *
   * @param uav_state current estimated state of the UAV dynamics
   * @param tracker_command current required control reference
   * @param context the step: its time and what the host read from the hardware API
   *
   * @return produced control output
   */
  ControlOutput updateActive(const mrs_msgs::UavState &uav_state, const mrs_msgs::TrackerCommand &tracker_command, const StepContext &context) {

    beginUpdate(context);

    return onUpdateActive(uav_state, tracker_command, context);
  }

  /**
   * @brief A request for the controller's status.
   *
   * @return the controller's status
   */
  virtual mrs_msgs::ControllerStatus getStatus() const = 0;

  /**
   * @brief It is called during every switch of reference frames of the UAV state estimate.
   * The controller should recalculate its internal states from old the frame to the new one.
   *
   * @param new_uav_state the new UavState which will come in the next update
   */
  virtual void switchOdometrySource([[maybe_unused]] const mrs_msgs::UavState &new_uav_state) {
  }

  /**
   * @brief Request for setting new constraints.
   *
   * @param constraints to be set
   */
  virtual Result setConstraints([[maybe_unused]] const mrs_msgs::DynamicsConstraints &constraints) {
    return notImplemented("setConstraints");
  }

protected:
  /// A controller without a loop.
  Controller() = default;

  /// A controller whose loop runs every `loop_period` (upstream's timer rate).
  explicit Controller(hypha::Duration loop_period) : loop_(loop_period) {
  }

  /// What updateInactive() does with the state, after the loop of the step has run.
  virtual void onUpdateInactive(const mrs_msgs::UavState &uav_state, const std::optional<mrs_msgs::TrackerCommand> &tracker_command,
                                const StepContext &context) = 0;

  /// What updateActive() does with the state and the command, and returns the output, after the loop of the step has run.
  virtual ControlOutput onUpdateActive(const mrs_msgs::UavState &uav_state, const mrs_msgs::TrackerCommand &tracker_command, const StepContext &context) = 0;

  /// The body of upstream's timer; nothing for a controller without one. It runs also while the controller is not active.
  virtual void onLoop() {
  }

  /// The answer of a command the controller does not implement.
  static Result notImplemented(const std::string &command) {
    return {false, command + "() is not implemented by this controller"};
  }

private:
  void beginUpdate(const StepContext &context) {

    const hypha::Time now = context.time.now;

    if (last_update_ && now < *last_update_) {
      throw std::logic_error("Controller: the time of the step went back");
    }
    last_update_ = now;

    if (loop_) {
      for (uint32_t ticks = loop_->poll(now); ticks > 0; ticks--) {
        onLoop();
      }
    }
  }

  std::optional<Ticker>      loop_;
  std::optional<hypha::Time> last_update_;
};

}  // namespace mrs_uav_managers

#endif
