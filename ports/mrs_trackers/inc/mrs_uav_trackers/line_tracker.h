#ifndef MRS_UAV_TRACKERS_LINE_TRACKER_H
#define MRS_UAV_TRACKERS_LINE_TRACKER_H

#include <mrs_uav_managers/ticker.h>
#include <mrs_uav_managers/tracker.h>

namespace mrs_uav_trackers
{

namespace line_tracker
{

/// The parameters of upstream's `config/*/line_tracker.yaml`: the table `[mrs_uav_trackers.line_tracker]`.
struct LineTrackerConfig
{
  double tracker_loop_rate;  // [Hz]

  double horizontal_speed;
  double horizontal_acceleration;

  double vertical_speed;
  double vertical_acceleration;

  double heading_gain;
  double heading_rate;

  /// Reads the table `config` points at; a missing, mistyped or out-of-range value throws hypha::ParameterError.
  static LineTrackerConfig read(const hypha::ConfigView &config);
};

/* //{ class LineTracker */

// state machine
typedef enum
{

  IDLE_STATE,
  STOP_MOTION_STATE,
  ACCELERATING_STATE,
  DECELERATING_STATE,
  STOPPING_STATE,

} States_t;

/// Flies the reference in a straight line to the goal, within the speed and acceleration limits,
/// stopping first when the goal changes.
///
/// Upstream ran its loop from a ROS timer at `tracker_loop_rate`; here update() runs it once for
/// each period of that rate that has passed, before it reads the reference.
class LineTracker : public mrs_uav_managers::Tracker {
public:
  explicit LineTracker(const LineTrackerConfig &config);

  mrs_uav_managers::Result activate(const std::optional<mrs_msgs::TrackerCommand> &last_tracker_cmd) override;
  void                     deactivate() override;
  bool                     resetStatic() override;

  std::optional<mrs_msgs::TrackerCommand> update(const mrs_msgs::UavState &uav_state, const mrs_uav_managers::ControlOutput &last_control_output,
                                                 const hypha::CycleTime &time) override;
  mrs_msgs::TrackerStatus                 getStatus() const override;
  mrs_uav_managers::Result                enableCallbacks(bool enable) override;
  mrs_uav_managers::Result                switchOdometrySource(const mrs_msgs::UavState &new_uav_state) override;

  mrs_uav_managers::Result setReference(const mrs_msgs::Reference &reference) override;

  mrs_uav_managers::Result setConstraints(const mrs_msgs::DynamicsConstraints &constraints) override;

  mrs_uav_managers::Result hover() override;

private:
  bool callbacks_enabled_ = true;

  void                     mainTimer();
  mrs_uav_managers::Ticker main_timer_;

  // | ------------------------ uav state ----------------------- |

  mrs_msgs::UavState uav_state_;
  bool               got_uav_state_ = false;

  // tracker's inner states
  double _tracker_dt_;
  bool   is_active_ = false;

  // | ----------------- internal state mmachine ---------------- |

  States_t current_state_vertical_    = IDLE_STATE;
  States_t previous_state_vertical_   = IDLE_STATE;
  States_t current_state_horizontal_  = IDLE_STATE;
  States_t previous_state_horizontal_ = IDLE_STATE;

  void changeStateHorizontal(States_t new_state);
  void changeStateVertical(States_t new_state);
  void changeState(States_t new_state);

  void stopHorizontalMotion(void);
  void stopVerticalMotion(void);
  void accelerateHorizontal(void);
  void accelerateVertical(void);
  void decelerateHorizontal(void);
  void decelerateVertical(void);
  void stopHorizontal(void);
  void stopVertical(void);

  // | ------------------ dynamics constraints ------------------ |

  double _horizontal_speed_;
  double _vertical_speed_;
  double _horizontal_acceleration_;
  double _vertical_acceleration_;
  double _heading_rate_;
  double _heading_gain_;

  // | ---------------------- desired goal ---------------------- |

  double goal_x_       = 0;
  double goal_y_       = 0;
  double goal_z_       = 0;
  double goal_heading_ = 0;
  bool   have_goal_    = false;

  // | ------------------- the state variables ------------------ |
  double state_x_       = 0;
  double state_y_       = 0;
  double state_z_       = 0;
  double state_heading_ = 0;

  double speed_x_       = 0;
  double speed_y_       = 0;
  double speed_heading_ = 0;

  double current_heading_            = 0;
  double current_vertical_direction_ = 0;

  double current_vertical_speed_   = 0;
  double current_horizontal_speed_ = 0;

  double current_horizontal_acceleration_ = 0;
  double current_vertical_acceleration_   = 0;
};

//}

}  // namespace line_tracker

}  // namespace mrs_uav_trackers

#endif
