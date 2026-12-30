#pragma once

/// @file
/// SlungLoadSim: the world of the flight, one step of 1 ms at a time, and /clock.
///
/// Until every aircraft has sent speeds for its rotors it holds everything still, as in a hover that has begun already, so
/// that no load falls while the nodes start.
///
///   in   uav1_rotors ..    slung_load_msgs/RotorSpeeds. A controller that is silent for silence_ms has its rotors stopped.
/// What the sensors say (table [effects]: with noise or without):
///   out  uav1_imu ..       sensor_msgs/Imu, without an orientation. Every 2 ms.
///   out  uav1_tension ..   geometry_msgs/WrenchStamped, the load cell at the hook, as force.z. Every 2 ms.
///   out  uav1_counted ..   slung_load_msgs/RotorSpeeds, as the motors turn. Every 2 ms.
///   out  uav1_fix ..       slung_load_msgs/Fix. Every 20 ms.
///   out  load_imu          sensor_msgs/Imu. Every 2 ms, after those of the aircraft.
///   out  ranges            slung_load_msgs/Ranges. Every 20 ms.
/// The truth, for whoever looks on:
///   out  uav1_odometry ..  nav_msgs/Odometry: the centre of mass, the linear velocity in the world. Every 2 ms.
///   out  formation         slung_load_msgs/FormationState. Every 5 ms.
///   out  least_tension     std_msgs/Float64: of all cables and all steps since the last message. Every 5 ms.
/// And
///   out  airborne          std_msgs/Bool, latched: true from the step in which it lets go.

#include "slung_load/messages.h"
#include "slung_load/plant.h"
#include "slung_load/sensors.h"

#include <geometry_msgs/WrenchStamped.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>

#include "slung_load_msgs/Ranges.h"
#include "slung_load_msgs/RotorSpeeds.h"

#include <deque>
#include <limits>

namespace slung_load {

/// What the parameter file has in [effects]. @throws hypha::ConfigError
Effects readEffects();

class SlungLoadSim final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  SlungLoadSim();

  // deques: a port is neither copied nor moved
  std::deque<hypha::Latest<slung_load_msgs::RotorSpeeds>>   rotors;
  std::deque<hypha::Output<sensor_msgs::Imu>>               imu;
  std::deque<hypha::Output<geometry_msgs::WrenchStamped>>   tension;
  std::deque<hypha::Output<slung_load_msgs::RotorSpeeds>>   counted;
  std::deque<hypha::Output<slung_load_msgs::Fix>>           fix;
  std::deque<hypha::Output<nav_msgs::Odometry>>             odometry;
  hypha::Output<sensor_msgs::Imu>                           load_imu{*this, "load_imu"};
  hypha::Output<slung_load_msgs::Ranges>                    ranges{*this, "ranges"};
  hypha::Output<slung_load_msgs::FormationState>            formation{*this, "formation"};
  hypha::Output<std_msgs::Float64>                          least_tension{*this, "least_tension"};
  hypha::Output<std_msgs::Bool>                             airborne{*this, "airborne", hypha::latched};

  hypha::State step(const hypha::CycleTime& time) override;

  const Plant& plant() const
  {
    return plant_;
  }

private:
  void measure(const hypha_msgs::RosTime& stamp);

  Vehicle  vehicle_;
  Effects  effects_;
  Plant    plant_;
  Sensors  sensors_;
  double   least_{std::numeric_limits<double>::infinity()};
  bool     airborne_{false};
  uint64_t steps_{0};
};

}  // namespace slung_load
