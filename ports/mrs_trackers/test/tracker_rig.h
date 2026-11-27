// The rig of the tracker tests: a clock that steps by the period of the tracker, and a UAV that
// follows every command exactly, so a tracker flies against a state that is consistent with its
// own reference. Nothing here starts a node.

#ifndef MRS_TRACKERS_TEST_TRACKER_RIG_H
#define MRS_TRACKERS_TEST_TRACKER_RIG_H

#include <hypha/hypha.h>
#include <hypha/message_stamp.h>

#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>
#include <mrs_uav_managers/tracker.h>
#include <mrs_uav_trackers/line_tracker.h>

#include <cmath>
#include <cstdint>
#include <optional>

namespace rig {

constexpr int64_t kPeriod = 10'000'000;  // 100 Hz, tracker_loop_rate of the test configuration
constexpr double  kDt     = 0.01;

inline mrs_uav_trackers::line_tracker::LineTrackerConfig lineTrackerConfig() {
  return {.tracker_loop_rate        = 100.0,
          .horizontal_speed         = 3.0,
          .horizontal_acceleration  = 1.0,
          .vertical_speed           = 1.0,
          .vertical_acceleration    = 1.0,
          .heading_gain             = 1.0,
          .heading_rate             = 0.5};
}

inline hypha::CycleTime stepAt(int64_t nanos) {
  hypha::CycleTime time;
  time.now   = hypha::Time::fromNanos(nanos);
  time.stamp = hypha::toRosTime(time.now);
  return time;
}

inline mrs_msgs::UavState stateOf(double x, double y, double z, double heading, double vx = 0, double vy = 0, double vz = 0) {
  mrs_msgs::UavState state;
  state.header.frame_id    = "uav1/world_origin";
  state.pose.position.x    = x;
  state.pose.position.y    = y;
  state.pose.position.z    = z;
  state.pose.orientation.z = std::sin(heading / 2);
  state.pose.orientation.w = std::cos(heading / 2);
  state.velocity.linear.x  = vx;
  state.velocity.linear.y  = vy;
  state.velocity.linear.z  = vz;
  return state;
}

/// A tracker, a clock of one step per tracker period and a UAV that is where the last command put it.
class Flight {
public:
  explicit Flight(mrs_uav_managers::Tracker &tracker, mrs_msgs::UavState start = stateOf(0, 0, 2, 0)) : tracker_(tracker), state_(start) {
  }

  /// One step: the tracker updates on the state of the UAV, and the UAV moves to the command.
  std::optional<mrs_msgs::TrackerCommand> step() {

    const std::optional<mrs_msgs::TrackerCommand> cmd = tracker_.update(state_, mrs_uav_managers::ControlOutput{}, mrs_uav_managers::StepContext{rig::stepAt(nanos_)});
    nanos_ += kPeriod;

    if (cmd) {
      state_ = stateOf(cmd->position.x, cmd->position.y, cmd->position.z, cmd->heading, cmd->velocity.x, cmd->velocity.y, cmd->velocity.z);
      last_  = cmd;
    }

    return cmd;
  }

  /// The UAV is somewhere else (the clock goes on).
  void moveTo(const mrs_msgs::UavState &state) {
    state_ = state;
  }

  /// The first step, which anchors the tracker's timer.
  void settle() {
    step();
  }

  const mrs_msgs::UavState                      &state() const { return state_; }
  const std::optional<mrs_msgs::TrackerCommand> &last() const { return last_; }
  int64_t                                        nanos() const { return nanos_; }

private:
  mrs_uav_managers::Tracker                     &tracker_;
  mrs_msgs::UavState                             state_;
  std::optional<mrs_msgs::TrackerCommand>        last_;
  int64_t                                        nanos_ = 20'000'000'000;
};

inline double horizontalSpeed(const mrs_msgs::TrackerCommand &cmd) {
  return std::hypot(cmd.velocity.x, cmd.velocity.y);
}

}  // namespace rig

#endif
