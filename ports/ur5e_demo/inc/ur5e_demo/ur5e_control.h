#pragma once

/// @file
/// Ur5eControl: the controller of the arm, one cycle that steps on each /joint_states.
///
/// It visits the Cartesian waypoints of the parameter file: the inverse kinematics (KDL) turns the
/// pose of a waypoint into joint positions, nearest the ones the arm has, and Ruckig plans the
/// motion to them online, at every step, within the velocity, acceleration and jerk limits, all
/// joints arriving together. Each step sends the next point of that trajectory on
/// /joint_command; the plant (ur5e_sim) tracks it. A pose on /goal replaces the waypoint
/// being visited, from where the arm is, at any moment (Ruckig plans from its state, so the
/// motion stays continuous in position, velocity and acceleration); the waypoints go on after
/// `goal_hold_s`.
///
///   in   /joint_states   sensor_msgs/JointState: the arm. It is the trigger; the first one
///                        starts the trajectory from where the arm is.
///   in   /goal           geometry_msgs/PoseStamped: a pose of the tool in the base frame. Optional.
///   in   /safety_lock    std_msgs/Bool: the lock of safety_watchdog. Optional (the table [ports.inputs.safety_lock]).
///                        True halts the arm as a pause does, and false lets it go on. With `silence_ms` in the
///                        table a lock that goes silent is locked, as twist_mux does: a watchdog that dies stops
///                        the arm.
///   out  /joint_command  sensor_msgs/JointState: the position and velocity of the trajectory.
///   out  /target_pose    geometry_msgs/PoseStamped, latched: the pose it is moving to.
///   out  /tool_path      nav_msgs/Path: the trail of the tool (forward kinematics of the measured arm), the last
///                        `trail_points` of them, one each `trail_period_s`.
///   out  /diagnostics    the tracking error of the arm, the step time, and the steps missed and the sends failed
///                        (the cycle's own counters, CycleNode::health()), once a second.
///
/// Four services, as request and reply topics (ports/request_reply), each call answered in the step that reads it:
///   home         std_srvs/Trigger    the arm goes to the joint positions `home` of the parameter file.
///   pause        std_srvs/SetBool    true: the arm brakes within its limits and stands; false: it goes on to
///                                    where it was going.
///   demo_mode    std_srvs/SetBool    true: the waypoints go on after a pose of /goal; false: the arm stands
///                                    at the end of each motion until it is given another (a goal, home).
///   set_target   ur5e_demo_msgs/SetTarget  a pose of the tool, as a pose on /goal, but answered (refused when
///                                    the pose is out of reach).

#include <hypha/companions/cycle_timer.h>
#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Bool.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>
#include <ur5e_demo_msgs/SetTarget.h>

#include <ruckig/ruckig.hpp>

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "request_reply/request_reply.h"
#include "ur5e_demo/kinematics.h"

namespace ur5e_demo {

struct Waypoint
{
  Pose   pose;
  double dwell_s;  ///< how long the arm stands there before the next one
};

class Ur5eControl final : public hypha::CycleNode
{
public:
  /// Reads the parameter file. @throws hypha::ConfigError for a value out of range or a chain
  /// that is no six-joint arm. A waypoint that cannot be reached is skipped, with a warning.
  Ur5eControl();

  hypha::Arrivals<sensor_msgs::JointState>  joint_states{*this, "joint_states", hypha::newestOnly};
  hypha::Latest<geometry_msgs::PoseStamped> goal{*this, "goal", optionalTopic, unsupervised};
  hypha::Latest<std_msgs::Bool>             safety_lock;
  hypha::Output<sensor_msgs::JointState>    joint_command{*this, "joint_command"};
  hypha::Output<geometry_msgs::PoseStamped> target_pose{*this, "target_pose", latched};
  hypha::Output<nav_msgs::Path>             tool_path;
  hypha::Output<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics"};
  hypha::DiagnosticUpdater                  diagnostic_updater_;

  request_reply::Server<std_srvs::Trigger>         home{*this, "home"};
  request_reply::Server<std_srvs::SetBool>         pause{*this, "pause"};
  request_reply::Server<std_srvs::SetBool>         demo_mode{*this, "demo_mode"};
  request_reply::Server<ur5e_demo_msgs::SetTarget> set_target{*this, "set_target"};

  hypha::State step(const hypha::CycleTime& time) override;

  enum class Phase
  {
    WaitingForState,  ///< no /joint_states yet
    Moving,           ///< Ruckig is planning to the target
    Dwelling,         ///< at the target
  };

  Phase phase() const
  {
    return phase_;
  }
  /// The index of the waypoint being visited or last visited; none before the first.
  std::optional<size_t> waypoint() const
  {
    return waypoint_;
  }
  /// The completed visits of waypoints: the first waypoint is visit 1.
  size_t visits() const
  {
    return visits_;
  }
  /// Paused by the service pause.
  bool paused() const
  {
    return paused_;
  }
  /// Locked by safety_watchdog (or by the silence of it).
  bool locked() const
  {
    return locked_;
  }
  bool demoMode() const
  {
    return demo_mode_;
  }
  /// The positions of the trajectory at the last step.
  const Joints& command() const
  {
    return command_;
  }
  Kinematics& kinematics()
  {
    return kinematics_;
  }
  const std::vector<Waypoint>& waypoints() const
  {
    return waypoints_;
  }

private:
  bool readState(const sensor_msgs::JointState& state);
  bool moveTo(const Pose& pose, const hypha::CycleTime& time);
  void visitNext(const hypha::CycleTime& time);
  void send(const hypha::CycleTime& time);
  void serve(const hypha::CycleTime& time, bool have_state);
  /// A pose of the tool as the next target: empty when the arm goes there, else the reason it does not.
  std::string goTo(const geometry_msgs::PoseStamped& message, const hypha::CycleTime& time);
  void goHome(const hypha::CycleTime& time);
  bool halted() const
  {
    return paused_ || locked_;
  }
  void resume();
  void trail(const hypha::CycleTime& time);
  void trackingDiagnostics(hypha::DiagnosticStatusWrapper& status);

  Kinematics                     kinematics_;
  std::vector<Waypoint>          waypoints_;
  std::string                    frame_id_;
  double                         period_s_;
  bool                           loop_;
  hypha::Duration                goal_hold_;

  ruckig::Ruckig<kJoints>           trajectory_;
  ruckig::InputParameter<kJoints>   input_;
  ruckig::OutputParameter<kJoints>  output_;

  Phase                  phase_{Phase::WaitingForState};
  Joints                 measured_{};
  Joints                 command_{};
  Joints                 command_velocity_{};
  std::optional<size_t>  waypoint_;
  size_t                 visits_{0};
  Pose                   target_{};
  hypha::Time            dwell_until_;
  hypha::Duration        dwell_{};
  bool                   to_waypoint_{false};   ///< the trajectory goes to a waypoint, not a goal
  bool                   target_changed_{false};

  Joints                 home_{};
  bool                   paused_{false};
  bool                   locked_{false};
  bool                   was_halted_{false};
  bool                   demo_mode_{true};
  bool                   resume_pending_{false};  ///< a pause stopped the arm before its target

  // the trail of the tool, and what the diagnostics report of the last second
  nav_msgs::Path         path_;
  size_t                 trail_points_;
  hypha::Duration        trail_period_;
  hypha::Time            trail_next_;
  hypha::companions::CycleTimer trail_publish_;
  bool                   trail_dirty_{false};
  double                 tracking_warn_rad_;
  bool                   safety_lock_expires_;
  double                 tracking_error_{0.0};      ///< the largest since the last report, rad
  double                 step_max_us_{0.0};
  double                 step_total_us_{0.0};
  uint64_t               steps_{0};
  hypha::CycleHealth     reported_health_{};  ///< the cycle's counters at the last report
};

}  // namespace ur5e_demo
