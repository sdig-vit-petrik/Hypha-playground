#pragma once

/// @file
/// The types of the algorithms as messages, and back.

#include "slung_load/measurements.h"
#include "slung_load/plan.h"
#include "slung_load/trajectory.h"
#include "slung_load/uav_controller.h"

#include <hypha/hypha.h>

#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>

#include "slung_load_msgs/Fix.h"
#include "slung_load_msgs/FormationState.h"
#include "slung_load_msgs/HookTrajectory.h"

#include <map>
#include <string>

namespace slung_load {

template <typename Message>
Vec3 fromMessage(const Message& v)
{
  return {v.x, v.y, v.z};
}

template <typename Message>
void toMessage(const Vec3& v, Message& message)
{
  message.x = v.x();
  message.y = v.y();
  message.z = v.z();
}

inline double seconds(const hypha_msgs::RosTime& stamp)
{
  return static_cast<double>(stamp.secs) + 1e-9 * static_cast<double>(stamp.nsecs);
}

/// Of the centre of mass, the linear velocity in the world: not as ROS has it, which has it in the body.
nav_msgs::Odometry        toMessage(const UavState& state);
UavState                  fromMessage(const nav_msgs::Odometry& message);
slung_load_msgs::FormationState toMessage(const State& state, const Outside& outside);
State                     fromMessage(const slung_load_msgs::FormationState& message);
Outside                   outsideOf(const slung_load_msgs::FormationState& message);
sensor_msgs::Imu          toMessage(const Imu& sample);
Imu                       fromMessage(const sensor_msgs::Imu& message);
slung_load_msgs::Fix      toMessage(const Fix& fix);
Fix                       fromMessage(const slung_load_msgs::Fix& message);
slung_load_msgs::HookTrajectory toMessage(const HookTrajectory& path);
/// Nothing for a message that is no trajectory: too short, over a minute long, of unequal lists, or with a value
/// that is not finite.
std::optional<HookTrajectory> fromMessage(const slung_load_msgs::HookTrajectory& message);

/// The plans of the parameter file: `[[plans]]`, each with a name and a file. @throws hypha::ConfigError
std::map<std::string, Plan> loadPlans();

}  // namespace slung_load
