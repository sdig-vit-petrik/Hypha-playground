#pragma once

/// @file
/// Mpc: every 50 ms, the trajectories of all four aircraft for the next 2 s (FormationPilot).
///
///   in   formation         slung_load_msgs/FormationState. Older than silence_ms, nothing is solved.
///   in   maneuver          slung_load_msgs/Maneuver: a plan of the parameter file and its start, or a hover
///   out  uav1_trajectory.. slung_load_msgs/HookTrajectory. When a solve fails nothing is sent: the aircraft have the last.
///   out  step_ms           std_msgs/Float64: how long this step took, solver and all else

#include "slung_load/formation_pilot.h"
#include "slung_load/messages.h"

#include <std_msgs/Float64.h>

#include "slung_load_msgs/Maneuver.h"

#include <deque>

namespace slung_load {

class Mpc final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Mpc();

  hypha::Latest<slung_load_msgs::FormationState>             formation{*this, "formation"};
  hypha::Latest<slung_load_msgs::Maneuver>                   maneuver{*this, "maneuver", hypha::advisory};
  std::deque<hypha::Output<slung_load_msgs::HookTrajectory>> trajectories;
  hypha::Output<std_msgs::Float64>                           step_ms{*this, "step_ms"};

  void step(const hypha::CycleTime& time) override;

private:
  void choose(const slung_load_msgs::Maneuver& wanted);

  Vehicle                     vehicle_;
  FormationPilot              pilot_;
  std::map<std::string, Plan> plans_;
  std::optional<Plan>         plan_;  ///< the one that is flown
  double                      plan_start_{0.0};
};

}  // namespace slung_load
