#pragma once

/// @file
/// UavEstimator: where one aircraft is (UavFilter), one odometry for each sample of its IMU, and what pulls on it (CellWatch).
/// The same program serves all four.
///
///   in   imu       sensor_msgs/Imu: angular velocity and linear acceleration, no orientation. The trigger.
///   in   fix       slung_load_msgs/Fix
///   in   tension   geometry_msgs/WrenchStamped: the load cell, force.z
///   in   counted   slung_load_msgs/RotorSpeeds, as the motors turn. Without them the cell is not judged anew.
///   out  odometry  nav_msgs/Odometry: the centre of mass, the linear velocity in the world, with the variances
///                       of position, attitude and velocity. Nothing before the first fix, or for a sample of the IMU that is
///                       refused.
///   out  pull      geometry_msgs/WrenchStamped: the tension, as it came; nothing while the cell lies.

#include "slung_load/cell_watch.h"
#include "slung_load/messages.h"
#include "slung_load/uav_filter.h"

#include <geometry_msgs/WrenchStamped.h>

#include "slung_load_msgs/RotorSpeeds.h"

namespace slung_load {

class UavEstimator : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  UavEstimator();

  hypha::Arrivals<sensor_msgs::Imu>           imu{*this, "imu"};
  hypha::Arrivals<slung_load_msgs::Fix>       fix{*this, "fix"};
  hypha::Latest<geometry_msgs::WrenchStamped> tension{*this, "tension", hypha::advisory};
  hypha::Latest<slung_load_msgs::RotorSpeeds> counted{*this, "counted", hypha::advisory};
  hypha::Output<nav_msgs::Odometry>           odometry{*this, "odometry"};
  hypha::Output<geometry_msgs::WrenchStamped> pull{*this, "pull"};

  hypha::State step(const hypha::CycleTime& time) override;

protected:
  explicit UavEstimator(const Vehicle& vehicle);
  const UavFilter& filter() const
  {
    return filter_;
  }
  bool believed() const  ///< the load cell
  {
    return believed_;
  }

private:
  UavFilter   filter_;
  CellWatch   watch_;
  bool        believed_{true};
  std::string frame_;
};

}  // namespace slung_load
