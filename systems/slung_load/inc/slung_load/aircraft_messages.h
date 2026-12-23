#pragma once

/// @file
/// What one aircraft sends and hears as messages, and back.

#include "slung_load/hook_trajectory.h"
#include "slung_load/measurements.h"
#include "slung_load/rotors.h"

#include <hypha/hypha.h>

#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>

#include "slung_load_msgs/Fix.h"
#include "slung_load_msgs/HookTrajectory.h"

#include <optional>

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

void toMessage(const Eigen::Quaterniond& q, geometry_msgs::Quaternion& message);
Eigen::Quaterniond fromMessage(const geometry_msgs::Quaternion& q);

/// Of the centre of mass, the linear velocity in the world: not as ROS has it, which has it in the body.
nav_msgs::Odometry toMessage(const UavState& state);
UavState fromMessage(const nav_msgs::Odometry& message);
sensor_msgs::Imu toMessage(const Imu& sample);
Imu fromMessage(const sensor_msgs::Imu& message);
slung_load_msgs::Fix toMessage(const Fix& fix);
Fix fromMessage(const slung_load_msgs::Fix& message);
slung_load_msgs::HookTrajectory toMessage(const HookTrajectory& path);
/// Nothing for a message that is no trajectory: too short, over a minute long, of unequal lists, or with a value
/// that is not finite.
std::optional<HookTrajectory> fromMessage(const slung_load_msgs::HookTrajectory& message);

}  // namespace slung_load
