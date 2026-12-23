#include "slung_load/messages.h"

#include <cmath>

namespace slung_load {

namespace {

constexpr double kLongest = 60.0;  // s, of a trajectory

void toQuaternion(const Eigen::Quaterniond& q, geometry_msgs::Quaternion& message)
{
  message.w = q.w();
  message.x = q.x();
  message.y = q.y();
  message.z = q.z();
}

Eigen::Quaterniond fromQuaternion(const geometry_msgs::Quaternion& q)
{
  return Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized();
}

}  // namespace

nav_msgs::Odometry toMessage(const UavState& state)
{
  nav_msgs::Odometry message;
  message.header.frame_id = "world";
  toMessage(state.position, message.pose.pose.position);
  toQuaternion(state.attitude, message.pose.pose.orientation);
  toMessage(state.velocity, message.twist.twist.linear);
  toMessage(state.rate, message.twist.twist.angular);
  return message;
}

UavState fromMessage(const nav_msgs::Odometry& message)
{
  return {fromMessage(message.pose.pose.position), fromMessage(message.twist.twist.linear),
          fromQuaternion(message.pose.pose.orientation), fromMessage(message.twist.twist.angular)};
}

slung_load_msgs::FormationState toMessage(const State& x, const Outside& outside)
{
  slung_load_msgs::FormationState message;
  message.header.frame_id = "world";
  toMessage(part(x, at::position), message.pose.position);
  toQuaternion(attitude(x), message.pose.orientation);
  toMessage(part(x, at::velocity), message.twist.linear);
  toMessage(part(x, at::body_rate), message.twist.angular);
  message.load_mass = outside.load_mass;
  toMessage(outside.wind, message.wind);
  for (int i = 0; i < kUavs; ++i) {
    toMessage(part(x, at::cable(i)), message.cable_direction[i]);
    toMessage(part(x, at::cable_rate(i)), message.cable_rate[i]);
    message.tension[i] = x[at::tension(i)];
  }
  return message;
}

State fromMessage(const slung_load_msgs::FormationState& message)
{
  State                    x = State::Zero();
  const Eigen::Quaterniond q = fromQuaternion(message.pose.orientation);
  x.segment<3>(at::position) = fromMessage(message.pose.position);
  x.segment<4>(at::attitude) << q.w(), q.vec();
  x.segment<3>(at::velocity) = fromMessage(message.twist.linear);
  x.segment<3>(at::body_rate) = fromMessage(message.twist.angular);
  for (int i = 0; i < kUavs; ++i) {
    x.segment<3>(at::cable(i)) = fromMessage(message.cable_direction[i]);
    x.segment<3>(at::cable_rate(i)) = fromMessage(message.cable_rate[i]);
    x[at::tension(i)] = message.tension[i];
  }
  return x;
}

Outside outsideOf(const slung_load_msgs::FormationState& message)
{
  return {message.load_mass, fromMessage(message.wind)};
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

std::map<std::string, Plan> loadPlans()
{
  std::map<std::string, Plan> plans;
  for (const hypha::ConfigView entry : hypha::config().list("plans")) {
    const std::string name = entry.required<std::string>("name", hypha::constraints::nonempty());
    try {
      if (!plans.emplace(name, Plan::load(entry.path("file"))).second) {
        throw hypha::ConfigError("two of the plans have the name '" + name + "'");
      }
    } catch (const hypha::ConfigError&) {
      throw;
    } catch (const std::exception& error) {
      throw hypha::ConfigError(error.what());
    }
  }
  return plans;
}

}  // namespace slung_load
