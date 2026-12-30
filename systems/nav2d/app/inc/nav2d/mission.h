#pragma once

/// @file
/// Mission: sends the goals of the mission to move_base, one after another, and says when it is done.
/// No ROS package is behind it: the `rostest` or script that sends a goal and waits for the result.
///
///   out  /move_base_simple/goal   geometry_msgs/PoseStamped, in the map frame
///   in   /move_base/status        move_base_msgs/MoveBaseStatus: the state of the goal
///   out  /nav2d_mission/done      std_msgs/Bool, latched: true once every goal is SUCCEEDED
///   out  /nav2d_mission/failed    std_msgs/Bool, latched: true when a goal is ABORTED or PREEMPTED, or the
///                                 mission is not done in `timeout_s`
///
/// With `loop`, the mission goes on for ever (a demo): the goals start again when the last is reached, `done` is
/// never set, and nothing fails: a goal that is ABORTED or PREEMPTED, or not reached in `goal_timeout_s`, is
/// skipped (the next goal replaces it in move_base). With `shuffle` each lap visits the goals in a new random
/// order (`seed` makes the orders the same in every run); no goal is first twice in a row.
///
/// A goal is sent `start_delay_s` after the first step, and again every `resend_s` until move_base says it
/// is ACTIVE (a goal sent before move_base has started is lost). Times are those of the cycle: simulated
/// time under /clock.

#include <hypha/hypha.h>

#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Bool.h>

#include <optional>
#include <random>
#include <vector>

#include "move_base_msgs/MoveBaseStatus.h"

namespace nav2d {

class Mission final : public hypha::CycleNode
{
public:
  /// Reads the parameter file. @throws hypha::ConfigError for goal lists of different lengths or none.
  Mission();

  hypha::Arrivals<move_base_msgs::MoveBaseStatus> status{*this, "status", hypha::optionalTopic, hypha::advisory, hypha::unsupervised};
  hypha::Output<geometry_msgs::PoseStamped>       goal{*this, "goal", hypha::maxPayloadDynamic(4096)};
  hypha::Output<std_msgs::Bool>                   done{*this, "done", hypha::latched};
  hypha::Output<std_msgs::Bool>                   failed{*this, "failed", hypha::latched};

  hypha::State step(const hypha::CycleTime& time) override;

  size_t goalsReached() const
  {
    return reached_;
  }
  /// The laps of the goals that are complete, with `loop`.
  size_t laps() const
  {
    return laps_;
  }
  /// The goals given up on, with `loop`.
  size_t skipped() const
  {
    return skipped_;
  }
  /// The index in the file of the goal the mission is on.
  size_t currentGoal() const
  {
    return order_[reached_ < order_.size() ? reached_ : 0];
  }
  bool isDone() const
  {
    return done_;
  }
  bool hasFailed() const
  {
    return failed_;
  }

private:
  struct Goal
  {
    double x, y, yaw;
  };
  geometry_msgs::PoseStamped message(const Goal& g, const hypha::CycleTime& time) const;
  bool isCurrent(const move_base_msgs::MoveBaseStatus& status) const;

  std::vector<Goal> goals_;
  double start_delay_s_, resend_s_, timeout_s_;
  bool loop_, shuffle_;
  double goal_timeout_s_;
  size_t laps_{0};
  size_t skipped_{0};
  std::vector<size_t> order_;           ///< the goals of the file, in the order of this lap
  std::mt19937 random_;
  std::optional<hypha::Time> goal_started_;
  void newLap();
  void nextGoal(const hypha::CycleTime& time);
  std::optional<hypha::Time> started_;
  std::optional<hypha::Time> last_sent_;
  size_t reached_{0};
  bool active_seen_{false};
  bool done_{false};
  bool failed_{false};
};

}  // namespace nav2d
