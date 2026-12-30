#pragma once

/// @file
/// Uav: the controller of one aircraft, one step for each odometry of it. The same program flies all four.
///
///   in   odometry      nav_msgs/Odometry: the centre of mass, the linear velocity in the world. The trigger.
///   in   tension       geometry_msgs/WrenchStamped: the load cell at the hook, force.z. Without one that is finite the planned pull
///                      counts.
///   in   imu           sensor_msgs/Imu and
///   in   counted       slung_load_msgs/RotorSpeeds, as the motors turn: from both, how strong the rotors are and how the wind
///                      pushes. Without them, or the tension, neither is learnt.
///   in   trajectory    slung_load_msgs/HookTrajectory: 2 s, of which a new one comes every 50 ms.
///   in   maneuver      slung_load_msgs/Maneuver: from it, and the plans of its own, what it flies when no trajectory comes for 0.5 s
///   out  rotor_speeds  slung_load_msgs/RotorSpeeds; nothing before the first trajectory.

#include "slung_load/orders.h"
#include "slung_load/uav_controller.h"

#include <geometry_msgs/WrenchStamped.h>

#include "slung_load_msgs/RotorSpeeds.h"

namespace slung_load {

/// Of the table [gains]. @throws hypha::ConfigError
UavGains readGains();

class Uav final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Uav();

  hypha::Arrivals<nav_msgs::Odometry>            odometry{*this, "odometry", hypha::newestOnly};
  hypha::Latest<geometry_msgs::WrenchStamped>    tension{*this, "tension"};
  hypha::Latest<sensor_msgs::Imu>                imu{*this, "imu"};
  hypha::Latest<slung_load_msgs::RotorSpeeds>    counted{*this, "counted"};
  hypha::Latest<slung_load_msgs::HookTrajectory> trajectory{*this, "trajectory", hypha::advisory};
  hypha::Latest<slung_load_msgs::Maneuver>       maneuver{*this, "maneuver", hypha::advisory};
  hypha::Output<slung_load_msgs::RotorSpeeds>    rotor_speeds{*this, "rotor_speeds"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  Vehicle       vehicle_;
  UavController controller_;
  Orders        orders_;
  int           number_;  ///< of the aircraft, from 0
  bool          alone_{false};
};

}  // namespace slung_load
