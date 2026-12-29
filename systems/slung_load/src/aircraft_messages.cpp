#include "slung_load/aircraft_messages.h"

namespace slung_load {

namespace {

constexpr double kLongest = 60.0;  // s, of a trajectory

}  // namespace

void toMessage(const Eigen::Quaterniond& q, geometry_msgs::Quaternion& message)
{
  message.w = q.w();
  message.x = q.x();
  message.y = q.y();
  message.z = q.z();
}

Eigen::Quaterniond fromMessage(const geometry_msgs::Quaternion& q)
{
  return Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized();
}

nav_msgs::Odometry toMessage(const UavState& state)
{
  nav_msgs::Odometry message;
  message.header.frame_id = "world";
  toMessage(state.position, message.pose.pose.position);
  toMessage(state.attitude, message.pose.pose.orientation);
  toMessage(state.velocity, message.twist.twist.linear);
  toMessage(state.rate, message.twist.twist.angular);
  return message;
}

UavState fromMessage(const nav_msgs::Odometry& message)
{
  return {fromMessage(message.pose.pose.position), fromMessage(message.twist.twist.linear),
          fromMessage(message.pose.pose.orientation), fromMessage(message.twist.twist.angular)};
}

sensor_msgs::Imu toMessage(const Imu& sample)
{
  sensor_msgs::Imu message;
  toMessage(sample.gyro, message.angular_velocity);
  toMessage(sample.accelerometer, message.linear_acceleration);
  message.orientation_covariance[0] = -1;  // as ROS says that there is no orientation
  return message;
}

Imu fromMessage(const sensor_msgs::Imu& message)
{
  return {fromMessage(message.angular_velocity), fromMessage(message.linear_acceleration)};
}

slung_load_msgs::Fix toMessage(const Fix& fix)
{
  slung_load_msgs::Fix message;
  message.header.frame_id = "world";
  toMessage(fix.position, message.position);
  toMessage(fix.velocity, message.velocity);
  message.heading = fix.heading;
  return message;
}

Fix fromMessage(const slung_load_msgs::Fix& message)
{
  return {fromMessage(message.position), fromMessage(message.velocity), message.heading};
}

slung_load_msgs::HookTrajectory toMessage(const HookTrajectory& path)
{
  slung_load_msgs::HookTrajectory message;
  message.header.frame_id = "world";
  message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(path.start));
  message.step = path.step;
  const auto add = [](const Vec3& v, auto& list) { toMessage(v, list.emplace_back()); };
  for (const HookTrajectory::Knot& knot : path.knots) {
    add(knot.position, message.position);
    add(knot.velocity, message.velocity);
    add(knot.acceleration, message.acceleration);
    add(knot.pull, message.pull);
  }
  return message;
}

std::optional<HookTrajectory> fromMessage(const slung_load_msgs::HookTrajectory& message)
{
  const size_t count = message.position.size();
  if (count < 2 || message.velocity.size() != count || message.acceleration.size() != count || message.pull.size() != count ||
      !(message.step > 0) || !(message.step * static_cast<double>(count) < kLongest)) {
    return std::nullopt;
  }
  HookTrajectory path{seconds(message.header.stamp), message.step, {}};
  for (size_t k = 0; k < count; ++k) {
    path.knots.push_back({fromMessage(message.position[k]), fromMessage(message.velocity[k]),
                          fromMessage(message.acceleration[k]), fromMessage(message.pull[k])});
    const HookTrajectory::Knot& knot = path.knots.back();
    if (!knot.position.allFinite() || !knot.velocity.allFinite() || !knot.acceleration.allFinite() || !knot.pull.allFinite()) {
      return std::nullopt;
    }
  }
  return path;
}

}  // namespace slung_load
