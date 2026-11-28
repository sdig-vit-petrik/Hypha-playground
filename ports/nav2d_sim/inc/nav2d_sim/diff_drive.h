#pragma once

/// @file
/// DiffDrive: a differential-drive robot on the plane: its commanded velocity, its pose, its
/// wheels and the odometry its wheels give. Deterministic: the same commands give the same
/// states, with no random noise. Pure physics, no node and no bus.

#include "nav2d_sim/grid_map.h"

namespace nav2d_sim {

/// A pose on the plane.
struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// What a /cmd_vel asks of the base: forward speed and turn rate.
struct Command
{
  double linear{0.0};   ///< m/s along the base's x
  double angular{0.0};  ///< rad/s about its z
};

struct DiffDriveParams
{
  double wheel_radius;       ///< m
  double wheel_separation;   ///< m between the wheels
  double collision_radius;   ///< m: the base is a disk
  double max_linear_velocity;    ///< m/s, the command is clamped to it
  double max_angular_velocity;   ///< rad/s
  double max_linear_acceleration;   ///< m/s^2; 0: the velocity follows the command at once
  double max_angular_acceleration;  ///< rad/s^2; 0: as above
  double odom_linear_scale;   ///< the wheel odometry's distance is the true one times this (1: exact)
  double odom_angular_scale;  ///< and its heading change times this
};

class DiffDrive
{
public:
  /// @throws std::invalid_argument for parameters that are not finite or not positive where
  ///         they must be, or an initial pose that is not finite.
  DiffDrive(const DiffDriveParams& params, const Pose2D& initial);

  /// Advances the robot by @p dt seconds under @p command: the velocity follows the clamped
  /// command within the accelerations, the pose moves along the arc of that velocity, and
  /// the wheels turn. A step that would end with the base on an obstacle of @p map (or outside
  /// it) is not taken: the base stops where it is, as against a wall. @p map may be null:
  /// nothing is an obstacle.
  void step(const Command& command, double dt, const GridMap* map);

  const Pose2D& pose() const
  {
    return pose_;
  }
  double linearVelocity() const
  {
    return v_;
  }
  double angularVelocity() const
  {
    return w_;
  }
  /// The change of the forward velocity over the last step, per second (what an IMU feels).
  double linearAcceleration() const
  {
    return a_;
  }
  /// The last step ended against an obstacle.
  bool collided() const
  {
    return collided_;
  }

  /// Wheel angles (rad, unbounded) and velocities (rad/s), positive when the wheel drives forward.
  double leftWheelPosition() const
  {
    return left_position_;
  }
  double rightWheelPosition() const
  {
    return right_position_;
  }
  double leftWheelVelocity() const
  {
    return left_velocity_;
  }
  double rightWheelVelocity() const
  {
    return right_velocity_;
  }

  /// The pose the wheels give, from the pose the robot started in, which is the origin of
  /// the odom frame.
  const Pose2D& odometry() const
  {
    return odom_;
  }

private:
  DiffDriveParams params_;
  Pose2D          pose_;
  Pose2D          odom_;
  double          v_{0.0};
  double          w_{0.0};
  double          a_{0.0};
  bool            collided_{false};
  double          left_position_{0.0};
  double          right_position_{0.0};
  double          left_velocity_{0.0};
  double          right_velocity_{0.0};
};

}  // namespace nav2d_sim
