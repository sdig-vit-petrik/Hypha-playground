#pragma once

/// @file
/// Estimator: where one aircraft is, by slung_load's filter. The same program serves all three.
///
///   in   imu       sensor_msgs/Imu: angular velocity and linear acceleration, no orientation. The trigger.
///   in   fix       slung_load_msgs/Fix
///   out  odometry  nav_msgs/Odometry: the centre of mass, the linear velocity in the world. Nothing before the
///                  first fix after a sample of the IMU, or for a sample that is refused.

#include "play_catch/setup.h"

#include "slung_load/aircraft_messages.h"
#include "slung_load/uav_filter.h"

namespace play_catch {

class Estimator final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Estimator();

  hypha::Arrivals<sensor_msgs::Imu>     imu{*this, "imu"};
  hypha::Arrivals<slung_load_msgs::Fix> fix{*this, "fix"};
  hypha::Output<nav_msgs::Odometry>     odometry{*this, "odometry"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  slung_load::UavFilter filter_;
  std::string           frame_;
};

}  // namespace play_catch
