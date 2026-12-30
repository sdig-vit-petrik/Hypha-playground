#pragma once

/// @file
/// Controller: flies one aircraft along its path (AircraftController), one step for each odometry of it. The same program flies all
/// three, and none of them knows of the others.
///
///   in   odometry      nav_msgs/Odometry: the centre of mass, the linear velocity in the world. The trigger.
///   in   imu           sensor_msgs/Imu and
///   in   counted       slung_load_msgs/RotorSpeeds, as the motors turn: from both, what the net pulls. Without them that is as before.
///   in   path          slung_load_msgs/HookTrajectory. When no new one comes it flies the last to its end and stays there.
///   out  rotor_speeds  slung_load_msgs/RotorSpeeds; nothing before the first path.
///   out  pull          geometry_msgs/Vector3Stamped, N, world: what the net pulls, by this aircraft's own account; nothing without imu and counted

#include "play_catch/aircraft_controller.h"

#include <geometry_msgs/Vector3Stamped.h>

#include "slung_load/aircraft_messages.h"

#include "slung_load_msgs/RotorSpeeds.h"

namespace play_catch {

class Controller final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Controller();

  hypha::Arrivals<nav_msgs::Odometry>            odometry{*this, "odometry", hypha::newestOnly};
  hypha::Latest<sensor_msgs::Imu>                imu{*this, "imu"};
  hypha::Latest<slung_load_msgs::RotorSpeeds>    counted{*this, "counted"};
  hypha::Latest<slung_load_msgs::HookTrajectory> path{*this, "path", hypha::advisory};
  hypha::Output<slung_load_msgs::RotorSpeeds>    rotor_speeds{*this, "rotor_speeds"};
  hypha::Output<geometry_msgs::Vector3Stamped>   pull{*this, "pull"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  Setup              setup_;
  AircraftController controller_;
};

}  // namespace play_catch
