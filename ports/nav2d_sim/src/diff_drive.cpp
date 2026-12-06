#include "nav2d_sim/diff_drive.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nav2d_sim {

namespace {

bool positive(double value)
{
  return value > 0.0 && std::isfinite(value);
}

bool nonNegative(double value)
{
  return value >= 0.0 && std::isfinite(value);
}

/// @p current moved towards @p target by at most @p limit (no limit when 0).
double approach(double current, double target, double limit)
{
  if (limit == 0.0) {
    return target;
  }
  return current + std::clamp(target - current, -limit, limit);
}

}  // namespace

DiffDrive::DiffDrive(const DiffDriveParams& params, const Pose2D& initial)
  : params_(params), pose_(initial)
{
  if (!positive(params.wheel_radius) || !positive(params.wheel_separation)
      || !positive(params.collision_radius) || !positive(params.max_linear_velocity)
      || !positive(params.max_angular_velocity) || !nonNegative(params.max_linear_acceleration)
      || !nonNegative(params.max_angular_acceleration) || !positive(params.odom_linear_scale)
      || !positive(params.odom_angular_scale)) {
    throw std::invalid_argument("nav2d_sim: the parameters of the robot are out of range");
  }
  if (!std::isfinite(initial.x) || !std::isfinite(initial.y) || !std::isfinite(initial.yaw)) {
    throw std::invalid_argument("nav2d_sim: the initial pose is not finite");
  }
}

void DiffDrive::step(const Command& command, double dt, const GridMap* map)
{
  if (!positive(dt)) {
    throw std::invalid_argument("nav2d_sim: the step is not a positive time");
  }
  // a command that is not a number asks for nothing
  const double wanted_v = std::isfinite(command.linear)
                            ? std::clamp(command.linear, -params_.max_linear_velocity,
                                         params_.max_linear_velocity)
                            : 0.0;
  const double wanted_w = std::isfinite(command.angular)
                            ? std::clamp(command.angular, -params_.max_angular_velocity,
                                         params_.max_angular_velocity)
                            : 0.0;
  const double previous_v = v_;
  double       v = approach(v_, wanted_v, params_.max_linear_acceleration * dt);
  double       w = approach(w_, wanted_w, params_.max_angular_acceleration * dt);

  // the arc of constant v and w over dt (exact)
  const double heading = pose_.yaw + w * dt;
  Pose2D       next = pose_;
  if (std::abs(w) > 1e-9) {
    next.x += v / w * (std::sin(heading) - std::sin(pose_.yaw));
    next.y -= v / w * (std::cos(heading) - std::cos(pose_.yaw));
  } else {
    next.x += v * dt * std::cos(pose_.yaw);
    next.y += v * dt * std::sin(pose_.yaw);
  }
  next.yaw = heading;

  collided_ = map != nullptr && map->collides(next.x, next.y, params_.collision_radius);
  if (collided_) {
    // against the obstacle: the base does not move, and stops
    v = 0.0;
    w = 0.0;
    next = pose_;
  }
  pose_ = next;
  // the yaw stays in (-pi, pi]: a base that turns for hours keeps its precision
  pose_.yaw = std::atan2(std::sin(pose_.yaw), std::cos(pose_.yaw));
  v_ = v;
  w_ = w;
  a_ = (v - previous_v) / dt;

  // the wheels, and the odometry they give: one step of the midpoint rule
  left_velocity_ = (v - w * params_.wheel_separation / 2.0) / params_.wheel_radius;
  right_velocity_ = (v + w * params_.wheel_separation / 2.0) / params_.wheel_radius;
  const double left_turn = left_velocity_ * dt;
  const double right_turn = right_velocity_ * dt;
  left_position_ += left_turn;
  right_position_ += right_turn;
  const double distance = params_.wheel_radius * (left_turn + right_turn) / 2.0
                        * params_.odom_linear_scale;
  // from the velocities, not the turns: a compiler that fuses right_velocity_ * dt - left_turn
  // into one multiply-add leaves the rounding of left_turn, a turn where the wheels agree
  const double turn = params_.wheel_radius * (right_velocity_ - left_velocity_) * dt
                    / params_.wheel_separation * params_.odom_angular_scale;
  odom_.x += distance * std::cos(odom_.yaw + turn / 2.0);
  odom_.y += distance * std::sin(odom_.yaw + turn / 2.0);
  odom_.yaw += turn;
  odom_.yaw = std::atan2(std::sin(odom_.yaw), std::cos(odom_.yaw));
}

}  // namespace nav2d_sim
