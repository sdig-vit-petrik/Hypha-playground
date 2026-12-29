#pragma once

/// @file
/// Nav2dSim: the plant of a 2D navigation stack, as one cycle that drives `/clock`.
///
/// A differential-drive robot (DiffDrive) in an occupancy grid (GridMap), as the base, the laser
/// and the IMU of a mobile robot would see it:
///
///   in   /cmd_vel        geometry_msgs/Twist: linear.x and angular.z. After silence_ms without
///                        one the robot stops (advisory: a silent stack is not a fault).
///   in   /map            nav_msgs/OccupancyGrid, latched, as map_server sends it. A new map
///                        replaces the old one. Without a map there is no scan and no collision.
///   out  /odom           nav_msgs/Odometry: the pose the wheels give, in the odom frame.
///   out  /scan           sensor_msgs/LaserScan: a ray cast of the map from the laser; +inf for no
///                        return in range, -inf for a wall nearer than range_min (REP 117).
///   out  /imu            sensor_msgs/Imu: yaw in the map frame, the yaw rate, the acceleration.
///   out  /joint_states   sensor_msgs/JointState: the two wheels.
///   out  /ground_truth   nav_msgs/Odometry: the pose of the base in the map frame. Optional.
///
/// It publishes no TF: odom to base_link is a state estimator's, the rest of the tree is
/// robot_state_publisher's from /joint_states.
///
/// The step is the clock step (`[clock] period_ms`): the plant advances by that much and each
/// sensor publishes when its own period (rate_hz) is due, and in the first step. With no random
/// numbers anywhere, the same commands at the same times give the same outputs.

#include <hypha/companions/cycle_timer.h>
#include <hypha/hypha.h>

#include <geometry_msgs/Twist.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/LaserScan.h>

#include <array>
#include <memory>
#include <optional>
#include <string>

#include "nav2d_sim/diff_drive.h"
#include "nav2d_sim/grid_map.h"

namespace nav2d_sim {

/// The frames of the headers.
struct Frames
{
  std::string odom, base, laser, imu, map;
};
/// The laser: where it is on the base, what it sees.
struct LaserParams
{
  Pose2D mount;  ///< in the base frame
  double angle_min, angle_max, range_min, range_max;
  size_t beams;
  double rate_hz;
};
/// The diagonals of the covariances the messages carry.
struct Covariances
{
  std::array<double, 6> odom_pose, odom_twist;
  std::array<double, 3> imu_orientation, imu_angular_velocity, imu_linear_acceleration;
};

class Nav2dSim final : public hypha::CycleNode
{
public:
  /// Reads the parameter file, as the other ports do. A value that is out of range, a sensor
  /// that is faster than the step, or a clock with no participant is a hypha::ConfigError.
  Nav2dSim();

  hypha::Latest<geometry_msgs::Twist>    cmd_vel{*this, "cmd_vel", hypha::advisory};
  hypha::Latest<nav_msgs::OccupancyGrid> map{*this, "map", hypha::unsupervised};
  hypha::Output<nav_msgs::Odometry>      odom{*this, "odom"};
  hypha::Output<sensor_msgs::LaserScan>  scan{*this, "scan"};
  hypha::Output<sensor_msgs::Imu>        imu{*this, "imu"};
  hypha::Output<sensor_msgs::JointState> joint_states{*this, "joint_states"};
  hypha::Output<nav_msgs::Odometry>      ground_truth{*this, "ground_truth", optionalTopic};

  hypha::State step(const hypha::CycleTime& time) override;

  const DiffDrive& robot() const
  {
    return robot_;
  }

  /// The map of the last step, if there is one.
  const GridMap* gridMap() const
  {
    return grid_.get();
  }

private:
  /// A sensor's period: due() is true in the first step and at each of its periods.
  struct Rate
  {
    explicit Rate(hypha::Hz rate) : timer(rate)
    {
    }
    bool due(const hypha::CycleTime& time)
    {
      const bool tick = static_cast<bool>(timer.poll(time));
      const bool first = !seen;
      seen = true;
      return tick || first;
    }
    hypha::companions::CycleTimer timer;
    bool              seen{false};
  };

  void publishOdometry(const hypha::CycleTime& time);
  void publishImu(const hypha::CycleTime& time);
  void publishJointStates(const hypha::CycleTime& time);
  void publishScan(const hypha::CycleTime& time);

  Frames                 frames_;
  double                 period_s_;
  DiffDrive              robot_;
  LaserParams            laser_;
  Covariances            covariances_;
  int                    occupied_threshold_;
  std::string            left_wheel_joint_, right_wheel_joint_;
  Rate                   odom_rate_, imu_rate_, joint_states_rate_, scan_rate_;
  std::unique_ptr<GridMap> grid_;
};

}  // namespace nav2d_sim
