#ifndef MRS_UAV_TRACKER_H
#define MRS_UAV_TRACKER_H

/* includes //{ */

#include <hypha/hypha.h>

#include <mrs_msgs/DynamicsConstraints.h>
#include <mrs_msgs/Reference.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/TrackerStatus.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <mrs_msgs/UavState.h>
#include <mrs_msgs/VelocityReference.h>

#include <mrs_uav_managers/control_output.h>

#include <optional>
#include <string>

//}

namespace mrs_uav_managers
{

/// The answer to a command, what upstream returned as a service response.
struct Result
{
  bool        success;
  std::string message;
};

/// A tracker turns the references it is given into the commands the controllers follow.
///
/// A plugin is a plain class. The control manager owns one object of each tracker named in its
/// parameter file and calls it from its own step, on one thread: no tracker has a thread, a
/// timer, a mutex or a port of its own. A tracker is built from its typed configuration (its
/// constructor throws hypha::ParameterError for a value it refuses) and needs nothing else of its
/// host; the clock arrives with every update().
///
/// Of the commands, a tracker implements those it supports; the others answer "not implemented".
class Tracker {

public:
  virtual ~Tracker() = default;

  /**
   * @brief It is called before the trackers output will be required and used. Should not take much time (within miliseconds).
   *
   * @param last_tracker_cmd the last command produced by the last active tracker. Should be used as an initial condition to maintain a smooth reference.
   *
   * @return true if success and message
   */
  virtual Result activate(const std::optional<mrs_msgs::TrackerCommand> &last_tracker_cmd) = 0;

  /**
   * @brief is called when this trackers output is no longer needed. However, it can be activated later.
   */
  virtual void deactivate() = 0;

  /**
   * @brief The most important routine. It is called with every state estimator update, also while the tracker is not active, and it should
   *        produce a new reference for the controllers. The run time should be as short as possible (<= 1 ms).
   *
   * @param uav_state the latest UAV state estimate
   * @param last_control_output the last controller's output (may be useful)
   * @param time the time of the step; its `stamp` is what a command carries
   *
   * @return the new reference for the controllers, empty when the tracker has none
   */
  virtual std::optional<mrs_msgs::TrackerCommand> update(const mrs_msgs::UavState &uav_state, const ControlOutput &last_control_output,
                                                         const hypha::CycleTime &time) = 0;

  /**
   * @brief A request for the tracker's status.
   *
   * @return the tracker's status
   */
  virtual mrs_msgs::TrackerStatus getStatus() const = 0;

  /**
   * @brief Request for reseting the tracker's states given the UAV is static.
   *
   * @return true if success
   */
  virtual bool resetStatic() {
    return false;
  }

  /**
   * @brief It is called during every switch of reference frames of the UAV state estimate.
   * The tracker should recalculate its internal states from old the frame to the new one.
   *
   * @param new_uav_state the new UavState which will come in the next update()
   */
  virtual Result switchOdometrySource([[maybe_unused]] const mrs_msgs::UavState &new_uav_state) {
    return notImplemented("switchOdometrySource");
  }

  /**
   * @brief Request for enabling/disabling callbacks.
   */
  virtual Result enableCallbacks([[maybe_unused]] bool enable) {
    return notImplemented("enableCallbacks");
  }

  /**
   * @brief Request for setting new constraints.
   */
  virtual Result setConstraints([[maybe_unused]] const mrs_msgs::DynamicsConstraints &constraints) {
    return notImplemented("setConstraints");
  }

  /**
   * @brief Request for a flight to a given coordinates.
   */
  virtual Result setReference([[maybe_unused]] const mrs_msgs::Reference &reference) {
    return notImplemented("setReference");
  }

  /**
   * @brief Request for desired velocity reference
   */
  virtual Result setVelocityReference([[maybe_unused]] const mrs_msgs::VelocityReference &reference) {
    return notImplemented("setVelocityReference");
  }

  /**
   * @brief Request for a flight along a given trajectory
   */
  virtual Result setTrajectoryReference([[maybe_unused]] const mrs_msgs::TrajectoryReference &trajectory) {
    return notImplemented("setTrajectoryReference");
  }

  /**
   * @brief Request for stopping the motion of the UAV.
   */
  virtual Result hover() {
    return notImplemented("hover");
  }

  /**
   * @brief Request to goto to the first trajectory coordinate.
   */
  virtual Result gotoTrajectoryStart() {
    return notImplemented("gotoTrajectoryStart");
  }

  /**
   * @brief Request to start tracking of the pre-loaded trajectory
   */
  virtual Result startTrajectoryTracking() {
    return notImplemented("startTrajectoryTracking");
  }

  /**
   * @brief Request to stop tracking of the pre-loaded trajectory. The hover() routine will be engaged, thus it should be implemented by the tracker.
   */
  virtual Result stopTrajectoryTracking() {
    return notImplemented("stopTrajectoryTracking");
  }

  /**
   * @brief Request to resume the previously stopped trajectory tracking.
   */
  virtual Result resumeTrajectoryTracking() {
    return notImplemented("resumeTrajectoryTracking");
  }

protected:
  /// The answer of a command the tracker does not implement; upstream returned a null response.
  static Result notImplemented(const std::string &command) {
    return {false, command + "() is not implemented by this tracker"};
  }
};

}  // namespace mrs_uav_managers

#endif
