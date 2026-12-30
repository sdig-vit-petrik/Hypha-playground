#pragma once

/// @file
/// LoadEstimator: how the load hangs, how heavy it is and what wind it is in (LoadFilter), on the computer that the load
/// carries.
///
///   in   imu               sensor_msgs/Imu of the load. The trigger.
///   in   ranges            slung_load_msgs/Ranges
///   in   uav1_odometry ..  nav_msgs/Odometry, from the estimator of each aircraft
///   in   uav1_tension ..   geometry_msgs/WrenchStamped: the load cells, force.z
///   out  formation         slung_load_msgs/FormationState, for every second sample of the IMU. Nothing before all inputs are
///                          there, or while an
///                          aircraft or its load cell is silent.

#include "slung_load/load_filter.h"
#include "slung_load/messages.h"

#include <geometry_msgs/WrenchStamped.h>

#include "slung_load_msgs/Ranges.h"

#include <deque>

namespace slung_load {

class LoadEstimator final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  LoadEstimator();

  hypha::Arrivals<sensor_msgs::Imu>                        imu{*this, "imu"};
  hypha::Arrivals<slung_load_msgs::Ranges>                 ranges{*this, "ranges"};
  std::deque<hypha::Latest<nav_msgs::Odometry>>            odometry;
  std::deque<hypha::Latest<geometry_msgs::WrenchStamped>>  tension;
  hypha::Output<slung_load_msgs::FormationState>           formation{*this, "formation"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  LoadFilter filter_;
  uint64_t   samples_{0};
};

}  // namespace slung_load
