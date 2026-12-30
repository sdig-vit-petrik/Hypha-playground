#pragma once

/// @file
/// UavOnboard: what one aircraft has on board below a FormationController. It passes on what its rotors are told, and is ready to fly by itself: it estimates where it is
/// (UavEstimator) and works out all the time what it would do along its own part of the plan (UavController). When it is told nothing for alone_after_s it does that.
///
///   in   imu, fix, tension, counted; out  odometry, pull: as UavEstimator has them
///   in   command       slung_load_msgs/RotorSpeeds, passed on at once
///   in   maneuver      slung_load_msgs/Maneuver: which plan it is part of
///   out  rotor_speeds  slung_load_msgs/RotorSpeeds; nothing before the first command: a flight does not begin alone

#include "slung_load/orders.h"
#include "slung_load/uav_controller.h"
#include "slung_load/uav_estimator.h"

#include <optional>

namespace slung_load {

class UavOnboard final : public UavEstimator
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  UavOnboard();

  hypha::Arrivals<slung_load_msgs::RotorSpeeds> command{*this, "command", hypha::newestOnly, hypha::advisory};
  hypha::Latest<slung_load_msgs::Maneuver>      maneuver{*this, "maneuver", hypha::advisory};
  hypha::Output<slung_load_msgs::RotorSpeeds>   rotor_speeds{*this, "rotor_speeds"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  explicit UavOnboard(const Vehicle& vehicle);
  std::optional<Rotors> alone(double now);  ///< what it would do by itself

  Vehicle                      vehicle_;
  UavGains                     gains_;
  std::optional<UavController> controller_;  ///< along its part of the plan that is ordered
  Orders                       orders_;
  int                          number_;      ///< of the aircraft, from 0
  double                       alone_after_s_;
  std::optional<double>        told_;        ///< s, the last time
  bool                         alone_{false};
};

}  // namespace slung_load
