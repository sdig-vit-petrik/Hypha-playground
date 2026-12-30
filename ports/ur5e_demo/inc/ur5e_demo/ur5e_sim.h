#pragma once

/// @file
/// Ur5eSim: the UR5e of mujoco_menagerie in MuJoCo, as one cycle that drives `/clock`.
///
/// The step is the clock step (`[clock] period_ms`, 1 ms): MuJoCo advances by that much (one or
/// more of its own steps, `substeps`) and the arm's state goes out in it. The joints are
/// the position servos of the model (a PD law with the gains of the model), so a command is a
/// target position, and the arm follows it as a real one would, a step late and with a lag.
///
///   in   /joint_command  sensor_msgs/JointState: target positions by joint name. A joint that
///                        is not named keeps its target; silent for silence_ms, the whole arm
///                        keeps the targets it has (advisory: a silent controller is no fault).
///   out  /joint_states   sensor_msgs/JointState: position, velocity and actuator torque, at
///                        every step.
///   out  /tcp_pose       geometry_msgs/PoseStamped: the model's tool site in the base frame,
///                        MuJoCo's own forward kinematics. Optional.
///   out  /robot_description  std_msgs/String, latched: the URDF of the arm, its meshes as
///                        file:// URLs of the model's directory, for the 3D view.

#include <hypha/hypha.h>

#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/String.h>

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

namespace ur5e_demo {

class Ur5eSim final : public hypha::CycleNode
{
  // before the outputs, whose payload bound is the size of the description
  std::string description_;

public:
  /// Reads the parameter file and loads the model.
  /// @throws hypha::ConfigError for a model that does not load, is no six-joint arm, a joint
  ///         or site the file names that the model lacks, or a clock with no participant.
  Ur5eSim();
  ~Ur5eSim() override;

  Ur5eSim(const Ur5eSim&) = delete;
  Ur5eSim& operator=(const Ur5eSim&) = delete;

  hypha::Latest<sensor_msgs::JointState>    joint_command{*this, "joint_command", hypha::advisory};
  hypha::Output<sensor_msgs::JointState>    joint_states{*this, "joint_states"};
  hypha::Output<geometry_msgs::PoseStamped> tcp_pose{*this, "tcp_pose", optionalTopic};
  hypha::Output<std_msgs::String>           robot_description;

  hypha::State step(const hypha::CycleTime& time) override;

  /// The joints of the model, in the order of its qpos: the names of /joint_states.
  const std::vector<std::string>& jointNames() const
  {
    return names_;
  }
  const mjModel* model() const
  {
    return model_;
  }
  const mjData* data() const
  {
    return data_;
  }

private:
  std::string frame_id_;
  mjModel*    model_{nullptr};
  mjData*     data_{nullptr};
  int         substeps_{1};
  int         site_{-1};
  bool        description_sent_{false};

  std::vector<std::string> names_;
  std::vector<int>         qpos_;      ///< the index of each joint in qpos
  std::vector<int>         dof_;       ///< and in qvel
  std::vector<int>         actuator_;  ///< the position servo of each joint
};

}  // namespace ur5e_demo
