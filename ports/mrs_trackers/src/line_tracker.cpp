/* includes //{ */

#include <mrs_uav_trackers/line_tracker.h>

#include <hypha_log/hypha_log.h>

#include <mrs_lib/attitude_converter.h>
#include <mrs_lib/utils.h>
#include <mrs_lib/geometry/cyclic.h>
#include <mrs_lib/geometry/misc.h>

#include <cmath>
#include <sstream>

HYPHA_LOG_MODULE_INIT("line_tracker")

//}

/* using //{ */

using radians = mrs_lib::geometry::radians;

//}

namespace mrs_uav_trackers
{

namespace line_tracker
{

const char *state_names[5] = {

    "IDLING", "STOPPING_MOTION", "ACCELERATING", "DECELERATING", "STOPPING"};

/* //{ LineTrackerConfig::read() */

LineTrackerConfig LineTrackerConfig::read(const hypha::ConfigView &config) {

  const auto positive = hypha::constraints::positive();

  LineTrackerConfig read;

  // the loop period is a whole number of nanoseconds: a rate above 1 GHz has none
  read.tracker_loop_rate = config.required<double>("tracker_loop_rate", hypha::constraints::range(1e-3, 1e9));

  read.horizontal_speed        = config.required<double>("horizontal_tracker.horizontal_speed", positive);
  read.horizontal_acceleration = config.required<double>("horizontal_tracker.horizontal_acceleration", positive);

  read.vertical_speed        = config.required<double>("vertical_tracker.vertical_speed", positive);
  read.vertical_acceleration = config.required<double>("vertical_tracker.vertical_acceleration", positive);

  read.heading_rate = config.required<double>("heading_tracker.heading_rate", positive);
  read.heading_gain = config.required<double>("heading_tracker.heading_gain", hypha::constraints::finite());

  return read;
}

//}

// | -------------- tracker's interface routines -------------- |

/* //{ LineTracker() */

LineTracker::LineTracker(const LineTrackerConfig &config)
    : main_timer_(hypha::Duration::fromSeconds(1.0 / config.tracker_loop_rate)),
      _horizontal_speed_(config.horizontal_speed),
      _vertical_speed_(config.vertical_speed),
      _horizontal_acceleration_(config.horizontal_acceleration),
      _vertical_acceleration_(config.vertical_acceleration),
      _heading_rate_(config.heading_rate),
      _heading_gain_(config.heading_gain) {

  _tracker_dt_ = 1.0 / double(config.tracker_loop_rate);

  HYPHA_LOG_INFO("tracker_dt: {:.2f}", _tracker_dt_);

  HYPHA_LOG_INFO("initialized");
}

//}

/* //{ activate() */

mrs_uav_managers::Result LineTracker::activate(const std::optional<mrs_msgs::TrackerCommand> &last_tracker_cmd) {

  std::stringstream ss;

  if (!got_uav_state_) {

    ss << "odometry not set";
    HYPHA_LOG_ERROR("{}", ss.str());
    return {false, ss.str()};
  }

  const mrs_msgs::UavState &uav_state = uav_state_;

  double uav_heading;

  try {
    uav_heading = mrs_lib::AttitudeConverter(uav_state.pose.orientation).getHeading();
  }
  catch (...) {
    ss << "could not calculate the UAV heading";
    return {false, ss.str()};
  }

  if (last_tracker_cmd) {

    // the last command is usable
    if (last_tracker_cmd->use_position_horizontal) {
      state_x_ = last_tracker_cmd->position.x;
      state_y_ = last_tracker_cmd->position.y;
    } else {
      state_x_ = uav_state.pose.position.x;
      state_y_ = uav_state.pose.position.y;
    }

    if (last_tracker_cmd->use_position_vertical) {
      state_z_ = last_tracker_cmd->position.z;
    } else {
      state_z_ = uav_state.pose.position.z;
    }

    if (last_tracker_cmd->use_heading) {
      state_heading_ = last_tracker_cmd->heading;
    } else if (last_tracker_cmd->use_orientation) {
      try {
        state_heading_ = mrs_lib::AttitudeConverter(last_tracker_cmd->orientation).getHeading();
      }
      catch (...) {
        state_heading_ = uav_heading;
      }
    } else {
      state_heading_ = uav_heading;
    }

    if (last_tracker_cmd->use_velocity_horizontal) {
      speed_x_ = last_tracker_cmd->velocity.x;
      speed_y_ = last_tracker_cmd->velocity.y;
    } else {
      speed_x_ = uav_state.velocity.linear.x;
      speed_y_ = uav_state.velocity.linear.y;
    }

    current_heading_          = atan2(speed_y_, speed_x_);
    current_horizontal_speed_ = sqrt(pow(speed_x_, 2) + pow(speed_y_, 2));

    current_vertical_speed_     = fabs(last_tracker_cmd->velocity.z);
    current_vertical_direction_ = last_tracker_cmd->velocity.z > 0 ? +1 : -1;

    current_horizontal_acceleration_ = 0;
    current_vertical_acceleration_   = 0;

    goal_heading_ = last_tracker_cmd->heading;

    HYPHA_LOG_INFO("initial condition: x={:.2f}, y={:.2f}, z={:.2f}, heading={:.2f}", last_tracker_cmd->position.x, last_tracker_cmd->position.y,
                   last_tracker_cmd->position.z, last_tracker_cmd->heading);
    HYPHA_LOG_INFO("initial condition: x_rate={:.2f}, y_rate={:.2f}, z_rate={:.2f}", speed_x_, speed_y_, current_vertical_speed_);

  } else {

    state_x_       = uav_state.pose.position.x;
    state_y_       = uav_state.pose.position.y;
    state_z_       = uav_state.pose.position.z;
    state_heading_ = uav_heading;

    speed_x_                  = uav_state.velocity.linear.x;
    speed_y_                  = uav_state.velocity.linear.y;
    current_heading_          = atan2(speed_y_, speed_x_);
    current_horizontal_speed_ = sqrt(pow(speed_x_, 2) + pow(speed_y_, 2));

    current_vertical_speed_     = fabs(uav_state.velocity.linear.z);
    current_vertical_direction_ = uav_state.velocity.linear.z > 0 ? +1 : -1;

    current_horizontal_acceleration_ = 0;
    current_vertical_acceleration_   = 0;

    goal_heading_ = uav_heading;

    HYPHA_LOG_WARN("the previous command is not usable for activation, using Odometry instead");
  }

  // --------------------------------------------------------------
  // |          horizontal initial conditions prediction          |
  // --------------------------------------------------------------

  double horizontal_t_stop, horizontal_stop_dist, stop_dist_x, stop_dist_y;

  horizontal_t_stop    = current_horizontal_speed_ / _horizontal_acceleration_;
  horizontal_stop_dist = (horizontal_t_stop * current_horizontal_speed_) / 2.0;
  stop_dist_x          = cos(current_heading_) * horizontal_stop_dist;
  stop_dist_y          = sin(current_heading_) * horizontal_stop_dist;

  // --------------------------------------------------------------
  // |           vertical initial conditions prediction           |
  // --------------------------------------------------------------

  double vertical_t_stop, vertical_stop_dist;

  vertical_t_stop    = current_vertical_speed_ / _vertical_acceleration_;
  vertical_stop_dist = current_vertical_direction_ * (vertical_t_stop * current_vertical_speed_) / 2.0;

  // --------------------------------------------------------------
  // |              heading initial condition  prediction             |
  // --------------------------------------------------------------

  goal_x_ = state_x_ + stop_dist_x;
  goal_y_ = state_y_ + stop_dist_y;
  goal_z_ = state_z_ + vertical_stop_dist;

  HYPHA_LOG_INFO("setting z goal to {:.2f}", goal_z_);

  is_active_ = true;

  ss << "activated";
  HYPHA_LOG_INFO("{}", ss.str());

  changeState(STOP_MOTION_STATE);

  return {true, ss.str()};
}

//}

/* //{ deactivate() */

void LineTracker::deactivate(void) {

  is_active_ = false;

  HYPHA_LOG_INFO("deactivated");
}

//}

/* //{ resetStatic() */

bool LineTracker::resetStatic(void) {

  if (!is_active_) {
    HYPHA_LOG_ERROR("can not reset, not active");
    return false;
  }

  HYPHA_LOG_INFO("reseting with no dynamics");

  const mrs_msgs::UavState &uav_state = uav_state_;

  double uav_heading;
  try {
    uav_heading = mrs_lib::AttitudeConverter(uav_state.pose.orientation).getHeading();
  }
  catch (...) {
    HYPHA_LOG_ERROR_THROTTLE(1.0, "could not calculate the UAV heading");
    return false;
  }

  state_x_       = uav_state_.pose.position.x;
  state_y_       = uav_state_.pose.position.y;
  state_z_       = uav_state_.pose.position.z;
  state_heading_ = uav_heading;

  speed_x_                  = 0;
  speed_y_                  = 0;
  current_heading_          = 0;
  current_horizontal_speed_ = 0;

  current_vertical_speed_     = 0;
  current_vertical_direction_ = 0;

  current_horizontal_acceleration_ = 0;
  current_vertical_acceleration_   = 0;

  goal_heading_ = uav_heading;

  changeState(IDLE_STATE);

  return true;
}

//}

/* //{ update() */

std::optional<mrs_msgs::TrackerCommand> LineTracker::update(const mrs_msgs::UavState &uav_state,
                                                            [[maybe_unused]] const mrs_uav_managers::ControlOutput &last_control_output,
                                                            const hypha::CycleTime                                 &time) {

  uav_state_ = uav_state;

  got_uav_state_ = true;

  // the timer of upstream: its body runs once for each period of tracker_loop_rate that has passed
  for (uint32_t ticks = main_timer_.poll(time.now); ticks > 0; ticks--) {
    mainTimer();
  }

  // up to this part the update() method is evaluated even when the tracker is not active
  if (!is_active_) {
    return {};
  }

  mrs_msgs::TrackerCommand tracker_cmd;

  tracker_cmd.header.stamp    = time.stamp;
  tracker_cmd.header.frame_id = uav_state.header.frame_id;

  tracker_cmd.position.x = state_x_;
  tracker_cmd.position.y = state_y_;
  tracker_cmd.position.z = state_z_;
  tracker_cmd.heading    = radians::wrap(state_heading_);

  tracker_cmd.velocity.x   = cos(current_heading_) * current_horizontal_speed_;
  tracker_cmd.velocity.y   = sin(current_heading_) * current_horizontal_speed_;
  tracker_cmd.velocity.z   = current_vertical_direction_ * current_vertical_speed_;
  tracker_cmd.heading_rate = speed_heading_;

  tracker_cmd.acceleration.x = 0;
  tracker_cmd.acceleration.y = 0;
  tracker_cmd.acceleration.z = current_vertical_direction_ * current_vertical_acceleration_;

  tracker_cmd.use_position_vertical   = 1;
  tracker_cmd.use_position_horizontal = 1;
  tracker_cmd.use_heading             = 1;
  tracker_cmd.use_heading_rate        = 1;
  tracker_cmd.use_velocity_vertical   = 1;
  tracker_cmd.use_velocity_horizontal = 1;
  tracker_cmd.use_acceleration        = 1;

  return {tracker_cmd};
}

//}

/* //{ getStatus() */

mrs_msgs::TrackerStatus LineTracker::getStatus() const {

  mrs_msgs::TrackerStatus tracker_status;

  tracker_status.active            = is_active_;
  tracker_status.callbacks_enabled = callbacks_enabled_;

  const bool idling = current_state_vertical_ == IDLE_STATE && current_state_horizontal_ == IDLE_STATE;

  if (idling)
    tracker_status.state = mrs_msgs::TrackerStatus::STATE_IDLE;
  else
    tracker_status.state = mrs_msgs::TrackerStatus::STATE_REFERENCE;

  tracker_status.have_goal = !idling;

  tracker_status.tracking_trajectory = false;

  return tracker_status;
}

//}

/* //{ enableCallbacks() */

mrs_uav_managers::Result LineTracker::enableCallbacks(bool enable) {

  mrs_uav_managers::Result res;
  std::stringstream        ss;

  if (enable != callbacks_enabled_) {

    callbacks_enabled_ = enable;

    ss << "callbacks " << (callbacks_enabled_ ? "enabled" : "disabled");
    HYPHA_LOG_INFO_THROTTLE(1.0, "{}", ss.str());

  } else {

    ss << "callbacks were already " << (callbacks_enabled_ ? "enabled" : "disabled");
    HYPHA_LOG_WARN_THROTTLE(1.0, "{}", ss.str());
  }

  res.message = ss.str();
  res.success = true;

  return res;
}

//}

/* switchOdometrySource() //{ */

mrs_uav_managers::Result LineTracker::switchOdometrySource(const mrs_msgs::UavState &new_uav_state) {

  const mrs_msgs::UavState &uav_state = uav_state_;

  double old_heading  = 0;
  double new_heading  = 0;
  bool   got_headings = true;

  try {
    old_heading = mrs_lib::AttitudeConverter(uav_state.pose.orientation).getHeading();
  }
  catch (...) {
    HYPHA_LOG_ERROR_THROTTLE(1.0, "could not calculate the old UAV heading");
    got_headings = false;
  }

  try {
    new_heading = mrs_lib::AttitudeConverter(new_uav_state.pose.orientation).getHeading();
  }
  catch (...) {
    HYPHA_LOG_ERROR_THROTTLE(1.0, "could not calculate the new UAV heading");
    got_headings = false;
  }

  mrs_uav_managers::Result res;

  if (!got_headings) {
    res.message = "could not calculate the heading difference";
    res.success = false;

    return res;
  }

  // | --------- recalculate the goal to new coordinates -------- |

  double dx       = new_uav_state.pose.position.x - uav_state.pose.position.x;
  double dy       = new_uav_state.pose.position.y - uav_state.pose.position.y;
  double dz       = new_uav_state.pose.position.z - uav_state.pose.position.z;
  double dheading = new_heading - old_heading;

  goal_x_ += dx;
  goal_y_ += dy;
  goal_z_ += dz;
  goal_heading_ += dheading;

  // | -------------------- update the state -------------------- |

  state_x_ += dx;
  state_y_ += dy;
  state_z_ += dz;
  state_heading_ += dheading;

  current_heading_ = atan2(goal_y_ - state_y_, goal_x_ - state_x_);

  res.message = "odometry source switched";
  res.success = true;

  return res;
}

//}

/* //{ hover() */

mrs_uav_managers::Result LineTracker::hover() {

  mrs_uav_managers::Result res;

  // --------------------------------------------------------------
  // |          horizontal initial conditions prediction          |
  // --------------------------------------------------------------

  current_horizontal_speed_ = sqrt(pow(uav_state_.velocity.linear.x, 2) + pow(uav_state_.velocity.linear.y, 2));
  current_vertical_speed_   = uav_state_.velocity.linear.z;
  current_heading_          = atan2(uav_state_.velocity.linear.y, uav_state_.velocity.linear.x);

  double horizontal_t_stop, horizontal_stop_dist, stop_dist_x, stop_dist_y;

  horizontal_t_stop    = current_horizontal_speed_ / _horizontal_acceleration_;
  horizontal_stop_dist = (horizontal_t_stop * current_horizontal_speed_) / 2.0;
  stop_dist_x          = cos(current_heading_) * horizontal_stop_dist;
  stop_dist_y          = sin(current_heading_) * horizontal_stop_dist;

  // --------------------------------------------------------------
  // |           vertical initial conditions prediction           |
  // --------------------------------------------------------------

  double vertical_t_stop, vertical_stop_dist;

  vertical_t_stop    = current_vertical_speed_ / _vertical_acceleration_;
  vertical_stop_dist = current_vertical_direction_ * (vertical_t_stop * current_vertical_speed_) / 2.0;

  // --------------------------------------------------------------
  // |                        set the goal                        |
  // --------------------------------------------------------------

  goal_x_ = state_x_ + stop_dist_x;
  goal_y_ = state_y_ + stop_dist_y;
  goal_z_ = state_z_ + vertical_stop_dist;

  res.message = "hover initiated";
  res.success = true;

  changeState(STOP_MOTION_STATE);

  return res;
}

//}

/* //{ setConstraints() */

mrs_uav_managers::Result LineTracker::setConstraints(const mrs_msgs::DynamicsConstraints &constraints) {

  mrs_uav_managers::Result res;

  // a speed or an acceleration that is zero, negative or not a number would divide by zero below
  for (const double limit : {constraints.horizontal_speed, constraints.horizontal_acceleration, constraints.vertical_ascending_speed,
                             constraints.vertical_ascending_acceleration, constraints.heading_speed}) {

    if (!(limit > 0) || !std::isfinite(limit)) {
      res.success = false;
      res.message = "constraints refused, every speed and acceleration used by the tracker has to be positive";
      return res;
    }
  }

  // this is the place to copy the constraints
  _horizontal_speed_        = constraints.horizontal_speed;
  _horizontal_acceleration_ = constraints.horizontal_acceleration;

  _vertical_speed_        = constraints.vertical_ascending_speed;
  _vertical_acceleration_ = constraints.vertical_ascending_acceleration;

  _heading_rate_ = constraints.heading_speed;

  res.success = true;
  res.message = "constraints updated";

  return res;
}

//}

/* //{ setReference() */

mrs_uav_managers::Result LineTracker::setReference(const mrs_msgs::Reference &reference) {

  mrs_uav_managers::Result res;

  goal_x_       = reference.position.x;
  goal_y_       = reference.position.y;
  goal_z_       = reference.position.z;
  goal_heading_ = radians::unwrap(reference.heading, state_heading_);

  HYPHA_LOG_INFO("received new setpoint {:.2f}, {:.2f}, {:.2f}, {:.2f}", goal_x_, goal_y_, goal_z_, goal_heading_);

  have_goal_ = true;

  changeState(STOP_MOTION_STATE);

  res.success = true;
  res.message = "reference set";

  return res;
}

//}

// | ----------------- state machine routines ----------------- |

/* //{ changeStateHorizontal() */

void LineTracker::changeStateHorizontal(States_t new_state) {

  previous_state_horizontal_ = current_state_horizontal_;
  current_state_horizontal_  = new_state;

  // just for ROS_INFO
  HYPHA_LOG_DEBUG("Switching horizontal state {} -> {}", state_names[previous_state_horizontal_], state_names[current_state_horizontal_]);
}

//}

/* //{ changeStateVertical() */

void LineTracker::changeStateVertical(States_t new_state) {

  previous_state_vertical_ = current_state_vertical_;
  current_state_vertical_  = new_state;

  // just for ROS_INFO
  HYPHA_LOG_DEBUG("Switching vertical state {} -> {}", state_names[previous_state_vertical_], state_names[current_state_vertical_]);
}

//}

/* //{ changeState() */

void LineTracker::changeState(States_t new_state) {

  changeStateVertical(new_state);
  changeStateHorizontal(new_state);
}

//}

// | --------------------- motion routines -------------------- |

/* //{ stopHorizontalMotion() */

void LineTracker::stopHorizontalMotion(void) {

  current_horizontal_speed_ -= _horizontal_acceleration_ * _tracker_dt_;

  if (current_horizontal_speed_ < 0) {
    current_horizontal_speed_        = 0;
    current_horizontal_acceleration_ = 0;
  } else {
    current_horizontal_acceleration_ = -_horizontal_acceleration_;
  }
}

//}

/* //{ stopVerticalMotion() */

void LineTracker::stopVerticalMotion(void) {

  current_vertical_speed_ -= _vertical_acceleration_ * _tracker_dt_;

  if (current_vertical_speed_ < 0) {
    current_vertical_speed_        = 0;
    current_vertical_acceleration_ = 0;
  } else {
    current_vertical_acceleration_ = -_vertical_acceleration_;
  }
}

//}

/* //{ accelerateHorizontal() */

void LineTracker::accelerateHorizontal(void) {

  // copy member variables
  const double goal_x = goal_x_, goal_y = goal_y_;
  const double state_x = state_x_, state_y = state_y_, current_horizontal_speed = current_horizontal_speed_;

  current_heading_ = atan2(goal_y - state_y, goal_x - state_x);

  const double current_heading = current_heading_;

  double horizontal_t_stop, horizontal_stop_dist, stop_dist_x, stop_dist_y;

  horizontal_t_stop    = current_horizontal_speed / _horizontal_acceleration_;
  horizontal_stop_dist = (horizontal_t_stop * current_horizontal_speed) / 2.0;
  stop_dist_x          = cos(current_heading) * horizontal_stop_dist;
  stop_dist_y          = sin(current_heading) * horizontal_stop_dist;

  current_horizontal_speed_ += _horizontal_acceleration_ * _tracker_dt_;

  if (current_horizontal_speed_ >= _horizontal_speed_) {
    current_horizontal_speed_        = _horizontal_speed_;
    current_horizontal_acceleration_ = 0;
  } else {
    current_horizontal_acceleration_ = _horizontal_acceleration_;
  }

  if (sqrt(pow(state_x + stop_dist_x - goal_x, 2) + pow(state_y + stop_dist_y - goal_y, 2)) < (2 * (_horizontal_speed_ * _tracker_dt_))) {

    current_horizontal_acceleration_ = 0;

    changeStateHorizontal(DECELERATING_STATE);
  }
}

//}

/* //{ accelerateVertical() */

void LineTracker::accelerateVertical(void) {

  const double goal_z                = goal_z_;
  const double state_z               = state_z_;
  const double current_vertical_speed = current_vertical_speed_;

  // set the right heading
  double tar_z = goal_z - state_z;

  // set the right vertical direction
  current_vertical_direction_ = mrs_lib::signum(tar_z);

  const double current_vertical_direction = current_vertical_direction_;

  // calculate the time to stop and the distance it will take to stop [vertical]
  double vertical_t_stop    = current_vertical_speed / _vertical_acceleration_;
  double vertical_stop_dist = (vertical_t_stop * current_vertical_speed) / 2.0;
  double stop_dist_z        = current_vertical_direction * vertical_stop_dist;

  current_vertical_speed_ += _vertical_acceleration_ * _tracker_dt_;

  if (current_vertical_speed_ >= _vertical_speed_) {
    current_vertical_speed_        = _vertical_speed_;
    current_vertical_acceleration_ = 0;
  } else {
    current_vertical_acceleration_ = _vertical_acceleration_;
  }

  if (fabs(state_z + stop_dist_z - goal_z) < (2 * (_vertical_speed_ * _tracker_dt_))) {

    current_vertical_acceleration_ = 0;

    changeStateVertical(DECELERATING_STATE);
  }
}

//}

/* //{ decelerateHorizontal() */

void LineTracker::decelerateHorizontal(void) {

  current_horizontal_speed_ -= _horizontal_acceleration_ * _tracker_dt_;

  if (current_horizontal_speed_ < 0) {
    current_horizontal_speed_ = 0;
  } else {
    current_horizontal_acceleration_ = -_horizontal_acceleration_;
  }

  const double current_horizontal_speed = current_horizontal_speed_;

  if (current_horizontal_speed == 0) {

    current_horizontal_acceleration_ = 0;

    changeStateHorizontal(STOPPING_STATE);
  }
}

//}

/* //{ decelerateVertical() */

void LineTracker::decelerateVertical(void) {

  current_vertical_speed_ -= _vertical_acceleration_ * _tracker_dt_;

  if (current_vertical_speed_ < 0) {
    current_vertical_speed_ = 0;
  } else {
    current_vertical_acceleration_ = -_vertical_acceleration_;
  }

  const double current_vertical_speed = current_vertical_speed_;

  if (current_vertical_speed == 0) {
    current_vertical_acceleration_ = 0;
    changeStateVertical(STOPPING_STATE);
  }
}

//}

/* //{ stopHorizontal() */

void LineTracker::stopHorizontal(void) {

  state_x_                         = 0.95 * state_x_ + 0.05 * goal_x_;
  state_y_                         = 0.95 * state_y_ + 0.05 * goal_y_;
  current_horizontal_acceleration_ = 0;
}

//}

/* //{ stopVertical() */

void LineTracker::stopVertical(void) {

  state_z_                       = 0.95 * state_z_ + 0.05 * goal_z_;
  current_vertical_acceleration_ = 0;
}

//}

// | ------------------------- timers ------------------------- |

/* //{ mainTimer() */

void LineTracker::mainTimer() {

  if (!is_active_) {
    return;
  }

  const double goal_x = goal_x_, goal_y = goal_y_, goal_z = goal_z_;
  const double state_x = state_x_, state_y = state_y_, state_z = state_z_;

  switch (current_state_horizontal_) {

    case IDLE_STATE:

      break;

    case STOP_MOTION_STATE:

      stopHorizontalMotion();

      break;

    case ACCELERATING_STATE:

      accelerateHorizontal();

      break;

    case DECELERATING_STATE:

      decelerateHorizontal();

      break;

    case STOPPING_STATE:

      stopHorizontal();

      break;
  }

  switch (current_state_vertical_) {

    case IDLE_STATE:

      break;

    case STOP_MOTION_STATE:

      stopVerticalMotion();

      break;

    case ACCELERATING_STATE:

      accelerateVertical();

      break;

    case DECELERATING_STATE:

      decelerateVertical();

      break;

    case STOPPING_STATE:

      stopVertical();

      break;
  }

  if (current_state_horizontal_ == STOP_MOTION_STATE && current_state_vertical_ == STOP_MOTION_STATE) {
    if (current_vertical_speed_ == 0 && current_horizontal_speed_ == 0) {
      if (have_goal_) {
        changeState(ACCELERATING_STATE);
      } else {
        changeState(STOPPING_STATE);
      }
    }
  }

  if (current_state_horizontal_ == STOPPING_STATE && current_state_vertical_ == STOPPING_STATE) {
    if (fabs(state_x - goal_x) < 1e-3 && fabs(state_y - goal_y) < 1e-3 && fabs(state_z - goal_z) < 1e-3) {

      state_x_ = goal_x;
      state_y_ = goal_y;
      state_z_ = goal_z;

      changeState(IDLE_STATE);

      have_goal_ = false;
    }
  }

  state_x_ += cos(current_heading_) * current_horizontal_speed_ * _tracker_dt_;
  state_y_ += sin(current_heading_) * current_horizontal_speed_ * _tracker_dt_;
  state_z_ += current_vertical_direction_ * current_vertical_speed_ * _tracker_dt_;

  // --------------------------------------------------------------
  // |                        heading tracking                        |
  // --------------------------------------------------------------

  // compute the desired heading rate
  double current_heading_rate;
  if (fabs(goal_heading_ - state_heading_) > M_PI)
    current_heading_rate = -_heading_gain_ * (goal_heading_ - state_heading_);
  else
    current_heading_rate = _heading_gain_ * (goal_heading_ - state_heading_);

  if (current_heading_rate > _heading_rate_) {
    current_heading_rate = _heading_rate_;
  } else if (current_heading_rate < -_heading_rate_) {
    current_heading_rate = -_heading_rate_;
  }

  // flap the resulted state_heading_ aroud PI
  state_heading_ += current_heading_rate * _tracker_dt_;

  if (fabs(state_heading_ - goal_heading_) < (2 * (_heading_rate_ * _tracker_dt_))) {
    state_heading_ = goal_heading_;
  }
}

//}

}  // namespace line_tracker

}  // namespace mrs_uav_trackers
