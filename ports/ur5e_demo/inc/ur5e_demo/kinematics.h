#pragma once

/// @file
/// Kinematics: the forward and inverse kinematics of the arm, KDL over the chain of the
/// parameter file. Pure computation: no node and no bus.

#include <hypha/hypha.h>

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_wdls.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ur5e_demo {

inline constexpr size_t kJoints = 6;

/// One value for each joint of the chain, in its order.
using Joints = std::array<double, kJoints>;

/// A pose: the position (m) and the fixed-axis roll, pitch and yaw (rad) of a frame in the base.
struct Pose
{
  std::array<double, 3> position{};
  std::array<double, 3> rpy{};
};

KDL::Frame toFrame(const Pose& pose);
Pose       toPose(const KDL::Frame& frame);

class Kinematics
{
public:
  /// The chain of the table [chain] of the parameter file: joints from `base` to `tip`, each
  /// a `fixed` or a `revolute` one with `xyz`, `rpy`, and for a revolute joint its `axis`,
  /// `lower` and `upper`.
  /// @throws hypha::ConfigError for a chain that is not six revolute joints, an axis of no
  ///         length, or a range that is empty.
  explicit Kinematics(const hypha::ConfigView& chain = hypha::config("chain"));

  Kinematics(const Kinematics&) = delete;
  Kinematics& operator=(const Kinematics&) = delete;

  /// The frames of the chain: its base, and the tool at its end.
  const std::string& base() const
  {
    return base_;
  }
  const std::string& tip() const
  {
    return tip_;
  }

  /// The names of the revolute joints, from the base.
  const std::vector<std::string>& jointNames() const
  {
    return names_;
  }
  const Joints& lower() const
  {
    return lower_;
  }
  const Joints& upper() const
  {
    return upper_;
  }

  /// The pose of the tip in the base at @p q.
  KDL::Frame forward(const Joints& q);

  /// The joint positions that put the tip at @p target, found from @p seed by Newton-Raphson
  /// with the joint limits, so that the arm gets there from where it is, on the branch it is on:
  /// the direct solution when the iteration converges, else the one reached by walking the tool
  /// to the target in small steps. Empty when it does not reach the target within @p tolerance
  /// (m and rad of the twist), as for a target out of reach. It iterates: a few milliseconds
  /// for a swing, and not for a step of a control loop that cannot spare them.
  std::optional<Joints> inverse(const KDL::Frame& target, const Joints& seed, double tolerance = 1e-6);

private:
  std::optional<Joints> solve(const KDL::Frame& target, const Joints& seed, double tolerance);

  KDL::Chain                          chain_;
  std::string                         base_;
  std::string                         tip_;
  std::vector<std::string>            names_;
  Joints                              lower_{};
  Joints                              upper_{};
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainIkSolverVel_wdls>      ikVelocity_;
  std::unique_ptr<KDL::ChainIkSolverPos_NR_JL>     ik_;
};

}  // namespace ur5e_demo
