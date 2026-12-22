#pragma once

/// @file
/// SlungLoadSim: the world of the flight, one step of 1 ms at a time, and /clock.
///
/// Until every aircraft has sent speeds for its rotors it holds everything still, as in a hover that has begun already, so
/// that no load falls while the nodes start.
///
///   in   uav1_rotors ..    slung_load_msgs/RotorSpeeds. A controller that is silent for silence_ms has its rotors stopped.
///   out  uav1_odometry ..  nav_msgs/Odometry, true: the centre of mass, the linear velocity in the world. Every 2 ms.
///   out  uav1_tension ..   geometry_msgs/WrenchStamped, true: the pull of the cable, as force.z. Just before the odometry.
///   out  formation         slung_load_msgs/FormationState, true. Every 5 ms.
///   out  airborne          std_msgs/Bool, latched: true from the step in which it lets go.

#include "slung_load/messages.h"
#include "slung_load/plant.h"

#include <geometry_msgs/WrenchStamped.h>
#include <std_msgs/Bool.h>

#include "slung_load_msgs/RotorSpeeds.h"

#include <deque>

namespace slung_load {

class SlungLoadSim final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  SlungLoadSim();

  // deques: a port is neither copied nor moved
  std::deque<hypha::Latest<slung_load_msgs::RotorSpeeds>>   rotors;
  std::deque<hypha::Output<nav_msgs::Odometry>>             odometry;
  std::deque<hypha::Output<geometry_msgs::WrenchStamped>>   tension;
  hypha::Output<slung_load_msgs::FormationState>            formation{*this, "formation"};
  hypha::Output<std_msgs::Bool>                             airborne{*this, "airborne", hypha::latched};

  void step(const hypha::CycleTime& time) override;

  const Plant& plant() const
  {
    return plant_;
  }

private:
  Vehicle  vehicle_;
  Plant    plant_;
  bool     airborne_{false};
  uint64_t steps_{0};
};

}  // namespace slung_load
