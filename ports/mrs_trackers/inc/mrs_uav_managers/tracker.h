#ifndef MRS_UAV_TRACKER_H
#define MRS_UAV_TRACKER_H

/* includes //{ */

#include <mrs_msgs/DynamicsConstraints.h>
#include <mrs_msgs/Reference.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/TrackerStatus.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <mrs_msgs/UavState.h>
#include <mrs_msgs/VelocityReference.h>

#include <mrs_uav_managers/control_output.h>
#include <mrs_uav_managers/step_context.h>
#include <mrs_uav_managers/ticker.h>

#include <cstdint>
#include <optional>
#include <stdexcept>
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
/// The contract of the host, which a tracker may rely on:
///  - update() is called with every state estimate, for every tracker, **also while the tracker is
///    not active**: it keeps the newest state, which activate() starts from. activate() before the
///    first update() has no state to start from and answers `success = false`; the host must
///    update a tracker before it activates it (the tracker held by the host as the null tracker
///    needs none).
///  - the time of update() never goes back (update() throws std::logic_error when it does).
///
/// Of the commands, a tracker implements those it supports; the others answer "not implemented".
///
/// The timer of upstream's trackers (a ROS timer at their own rate) is the one entry of the base
/// class: a tracker that has one gives its period to the constructor and implements onLoop(), the
/// body of the timer. update() runs onLoop() once for each period that has passed, and only then
/// calls onUpdate(), so that the command a tracker returns is the one that follows the loop, as it
/// was with the timer of the ROS system.
class Tracker {

public:
  virtual ~Tracker() = default;

  /**
   * @brief It is called before the trackers output will be required and used. Should not take much time (within miliseconds).
   *        A tracker that starts from the UAV state answers `success = false` until update() has given it one.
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
   *        It runs the loop of the tracker (onLoop(), once for each of its periods that has passed since the previous call) and then onUpdate().
   *
   * @param uav_state the latest UAV state estimate
   * @param last_control_output the last controller's output (may be useful)
   * @param context the step: its time
   *
   * @return the new reference for the controllers, empty when the tracker has none
   */
  std::optional<mrs_msgs::TrackerCommand> update(const mrs_msgs::UavState &uav_state, const ControlOutput &last_control_output,
                                                 const StepContext &context) {

    const hypha::Time now = context.time.now;

    if (last_update_ && now < *last_update_) {
      throw std::logic_error("Tracker::update(): the time of the step went back");
    }
    last_update_ = now;

    if (loop_) {
      for (uint32_t ticks = loop_->poll(now); ticks > 0; ticks--) {
        onLoop();
      }
    }

    return onUpdate(uav_state, last_control_output, context);
  }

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
  /// A tracker without a loop.
  Tracker() = default;

  /// A tracker whose loop runs every `loop_period` (upstream's timer rate).
  explicit Tracker(hypha::Duration loop_period) : loop_(loop_period) {
  }

  /// What update() does with the state and returns the command, after the loop of the step has run.
  virtual std::optional<mrs_msgs::TrackerCommand> onUpdate(const mrs_msgs::UavState &uav_state, const ControlOutput &last_control_output,
                                                           const StepContext &context) = 0;

  /// The body of upstream's timer; nothing for a tracker without one. It runs also while the tracker is not active.
  virtual void onLoop() {
  }

  /// The answer of a command the tracker does not implement; upstream returned a null response.
  static Result notImplemented(const std::string &command) {
    return {false, command + "() is not implemented by this tracker"};
  }

private:
  std::optional<Ticker>       loop_;
  std::optional<hypha::Time> last_update_;
};

}  // namespace mrs_uav_managers

#endif
