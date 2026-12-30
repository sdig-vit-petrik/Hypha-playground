#pragma once

/// @file
/// Supervisor: whether a plan may begin. It watches, 50 times a second, all that a plan needs; what fails in the middle of
/// one is up to the aircraft, which fly on alone (UavController::own).
///
///   in   formation     slung_load_msgs/FormationState
///   in   step_ms       std_msgs/Float64, of the MPC, for each solution
///   in   maneuver      slung_load_msgs/Maneuver: where the load should be
///   in   uavN_odometry nav_msgs/Odometry, with how far off it may be
///   in   uavN_tension  geometry_msgs/WrenchStamped
///   out  health        slung_load_msgs/Health, at every step
///
/// An input that is silent for its silence_ms has failed.

#include "slung_load/orders.h"

#include <geometry_msgs/WrenchStamped.h>
#include <std_msgs/Float64.h>

#include "slung_load_msgs/Health.h"

#include <deque>

namespace slung_load {

class Supervisor final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Supervisor();

  hypha::Latest<slung_load_msgs::FormationState>           formation{*this, "formation", hypha::advisory};
  hypha::Latest<std_msgs::Float64>                         step_ms{*this, "step_ms", hypha::advisory};
  hypha::Latest<slung_load_msgs::Maneuver>                 maneuver{*this, "maneuver", hypha::advisory};
  std::deque<hypha::Latest<nav_msgs::Odometry>>            odometry;
  std::deque<hypha::Latest<geometry_msgs::WrenchStamped>>  tension;
  hypha::Output<slung_load_msgs::Health>                   health{*this, "health"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  std::string wrong(double now);

  Orders                    orders_;
  double                    off_m_, uncertain_m_, slack_n_, slack_s_, wind_m_s_, settle_s_;
  std::array<double, kUavs> taut_{};  ///< when each cable last was
  std::optional<double>     well_;    ///< since when nothing is wrong
  std::string               said_;
};

}  // namespace slung_load
