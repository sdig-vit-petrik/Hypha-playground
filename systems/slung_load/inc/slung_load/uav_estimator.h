#pragma once

/// @file
/// UavEstimator: where one aircraft is (UavFilter), one odometry for each sample of its IMU. The same program serves all four.
///
///   in   imu       sensor_msgs/Imu: angular velocity and linear acceleration, no orientation. The trigger.
///   in   fix       slung_load_msgs/Fix
///   out  odometry  nav_msgs/Odometry: the centre of mass, the linear velocity in the world, with the variances
///                       of position, attitude and velocity. Nothing before the first fix, or for a sample of the IMU that is
///                       refused.

#include "slung_load/messages.h"
#include "slung_load/uav_filter.h"

namespace slung_load {

class UavEstimator final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  UavEstimator();

  hypha::Arrivals<sensor_msgs::Imu>     imu{*this, "imu"};
  hypha::Arrivals<slung_load_msgs::Fix> fix{*this, "fix"};
  hypha::Output<nav_msgs::Odometry>     odometry{*this, "odometry"};

  void step(const hypha::CycleTime& time) override;

private:
  UavFilter   filter_;
  std::string frame_;
};

}  // namespace slung_load
