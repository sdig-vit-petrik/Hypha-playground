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
///   out  /joint_command  sensor_msgs/JointState: the position and velocity of the trajectory.
///   out  /target_pose    geometry_msgs/PoseStamped, latched: the pose it is moving to.

#include <hypha/hypha.h>

#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/JointState.h>

#include <ruckig/ruckig.hpp>

#include <optional>
#include <string>
#include <vector>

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
  hypha::Output<sensor_msgs::JointState>    joint_command{*this, "joint_command"};
  hypha::Output<geometry_msgs::PoseStamped> target_pose{*this, "target_pose", latched};

  void step(const hypha::CycleTime& time) override;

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
};

}  // namespace ur5e_demo
