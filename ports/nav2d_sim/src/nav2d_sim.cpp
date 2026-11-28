#include "nav2d_sim/nav2d_sim.h"

#include <hypha_log/hypha_log.h>

#include <cmath>
#include <limits>
#include <stdexcept>

HYPHA_LOG_MODULE_INIT("nav2d_sim")

namespace nav2d_sim {

namespace {

namespace constraints = hypha::constraints;

/// Standard gravity: the acceleration a level IMU feels along its z (REP 145).
constexpr double kGravity = 9.80665;

Frames readFrames()
{
  const hypha::ConfigView frames = hypha::config("frames");
  return {
    frames.required<std::string>("odom", constraints::nonempty()),
    frames.required<std::string>("base", constraints::nonempty()),
    frames.required<std::string>("laser", constraints::nonempty()),
    frames.required<std::string>("imu", constraints::nonempty()),
    frames.required<std::string>("map", constraints::nonempty())};
}

/// The period of the clock step, in seconds.
double readPeriod()
{
  const int64_t period_ms = hypha::config("clock").required<int64_t>("period_ms", constraints::range(1, 1000));
  return static_cast<double>(period_ms) / 1000.0;
}

DiffDriveParams readRobot()
{
  const hypha::ConfigView robot = hypha::config("robot");
  return {
    robot.required<double>("wheel_radius", constraints::positive()),
    robot.required<double>("wheel_separation", constraints::positive()),
    robot.required<double>("collision_radius", constraints::positive()),
    robot.required<double>("max_linear_velocity", constraints::positive()),
    robot.required<double>("max_angular_velocity", constraints::positive()),
    robot.required<double>("max_linear_acceleration", constraints::range(0.0, 1.0e6)),
    robot.required<double>("max_angular_acceleration", constraints::range(0.0, 1.0e6)),
    hypha::config("odom").required<double>("linear_scale", constraints::positive()),
    hypha::config("odom").required<double>("angular_scale", constraints::positive())};
}

Pose2D readInitialPose()
{
  const hypha::ConfigView pose = hypha::config("initial_pose");
  return {
    pose.required<double>("x", constraints::finite()), pose.required<double>("y", constraints::finite()),
    pose.required<double>("yaw", constraints::finite())};
}

LaserParams readLaser()
{
  const hypha::ConfigView laser = hypha::config("laser");
  LaserParams             params{};
  params.mount = {
    laser.required<double>("x", constraints::finite()), laser.required<double>("y", constraints::finite()),
    laser.required<double>("yaw", constraints::finite())};
  params.angle_min = laser.required<double>("angle_min", constraints::finite());
  params.angle_max = laser.required<double>("angle_max", constraints::finite());
  params.range_min = laser.required<double>("range_min", constraints::finite());
  params.range_max = laser.required<double>("range_max", constraints::positive());
  params.beams = static_cast<size_t>(laser.required<int64_t>("beams", constraints::range(2, 100000)));
  params.rate_hz = laser.required<double>("rate_hz", constraints::positive());
  if (!(params.angle_max > params.angle_min)) {
    throw hypha::ConfigError("nav2d_sim: [laser] angle_max must be above angle_min");
  }
  if (params.range_min < 0.0 || !(params.range_min < params.range_max)) {
    throw hypha::ConfigError("nav2d_sim: [laser] range_min must be in [0, range_max)");
  }
  return params;
}

Covariances readCovariances()
{
  const hypha::ConfigView odom = hypha::config("odom");
  const hypha::ConfigView imu = hypha::config("imu");
  return {
    odom.requiredArray<double, 6>("pose_covariance_diagonal"),
    odom.requiredArray<double, 6>("twist_covariance_diagonal"),
    imu.requiredArray<double, 3>("orientation_covariance_diagonal"),
    imu.requiredArray<double, 3>("angular_velocity_covariance_diagonal"),
    imu.requiredArray<double, 3>("linear_acceleration_covariance_diagonal")};
}

/// The robot of the parameters, or a ConfigError that says what the model refused.
DiffDrive makeRobot()
{
  try {
    return DiffDrive(readRobot(), readInitialPose());
  } catch (const std::invalid_argument& error) {
    throw hypha::ConfigError(error.what());
  }
}

/// The period of the sensor of table @p name. A sensor cannot be faster than the step that
/// advances the robot: it would publish the same state twice.
double sensorRate(const std::string& name, double period_s)
{
  const double rate = hypha::config(name).required<double>("rate_hz", constraints::positive());
  if (1.0 / rate < period_s * (1.0 - 1e-9)) {
    throw hypha::ConfigError(
      "nav2d_sim: [" + name + "] rate_hz " + std::to_string(rate) + " is faster than the step of period_ms");
  }
  return rate;
}

/// An orientation of @p yaw about z.
geometry_msgs::Quaternion quaternionOfYaw(double yaw)
{
  geometry_msgs::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

/// The 6 x 6 covariance, row-major, with @p diagonal.
std::array<double, 36> diagonal(const std::array<double, 6>& values)
{
  std::array<double, 36> covariance{};
  for (size_t i = 0; i < 6; ++i) {
    covariance[i * 6 + i] = values[i];
  }
  return covariance;
}

/// The 3 x 3 covariance, row-major, with @p diagonal.
std::array<double, 9> diagonal(const std::array<double, 3>& values)
{
  std::array<double, 9> covariance{};
  for (size_t i = 0; i < 3; ++i) {
    covariance[i * 3 + i] = values[i];
  }
  return covariance;
}

}  // namespace

Nav2dSim::Nav2dSim()
  : frames_(readFrames()),
    period_s_(readPeriod()),
    robot_(makeRobot()),
    laser_(readLaser()),
    covariances_(readCovariances()),
    occupied_threshold_(
      static_cast<int>(hypha::config("map").required<int64_t>("occupied_threshold", constraints::range(1, 100)))),
    left_wheel_joint_(hypha::config("joint_states").required<std::string>("left_wheel_joint", constraints::nonempty())),
    right_wheel_joint_(hypha::config("joint_states").required<std::string>("right_wheel_joint", constraints::nonempty())),
    odom_rate_(hypha::Hz(sensorRate("odom", period_s_))),
    imu_rate_(hypha::Hz(sensorRate("imu", period_s_))),
    joint_states_rate_(hypha::Hz(sensorRate("joint_states", period_s_))),
    scan_rate_(hypha::Hz(sensorRate("laser", period_s_)))
{
  // the step is the clock step: the plant, and /clock, advance together
  const hypha::ConfigView clock = hypha::config("clock");
  this->setRate(hypha::Hz(1.0 / period_s_));
  hypha::ClockDriverOptions driver;
  driver.start = hypha::Time::fromSeconds(clock.required<double>("start_s", constraints::finite()));
  driver.timeout = hypha::Duration::fromSeconds(clock.required<double>("timeout_s", constraints::positive()));
  // Unset: as fast as the participants allow; 1.0 paces the run to the wall clock.
  driver.realTimeFactor = clock.optional<double>("real_time_factor", constraints::positive());
  for (const hypha::ConfigView entry : clock.list("participants")) {
    driver.participants.push_back(entry.required<std::string>("", constraints::nonempty()));
  }
  if (driver.participants.empty()) {
    throw hypha::ConfigError("nav2d_sim: [clock] participants names no node: a clock driver steps before any node joins");
  }
  this->setClockDriver(driver);
}

void Nav2dSim::step(const hypha::CycleTime& time)
{
  // the timers are polled in every step, first
  const bool odom_due = odom_rate_.due(time);
  const bool imu_due = imu_rate_.due(time);
  const bool joint_states_due = joint_states_rate_.due(time);
  const bool scan_due = scan_rate_.due(time);

  // a map: the first one, or another one
  if (map.fresh()) {
    try {
      grid_ = std::make_unique<GridMap>(*map, occupied_threshold_);
    } catch (const std::invalid_argument& error) {
      HYPHA_LOG_ERROR("the map is refused, the old one stays: {}", error.what());
    }
  }

  // a command that went silent is no command: the robot stops
  Command command;
  if (cmd_vel.usable()) {
    command = {cmd_vel->linear.x, cmd_vel->angular.z};
  }
  robot_.step(command, period_s_, grid_.get());
  if (robot_.collided()) {
    HYPHA_LOG_WARN_THROTTLE(1.0, "the robot is against an obstacle at ({:.2f}, {:.2f})", robot_.pose().x, robot_.pose().y);
  }

  if (odom_due) {
    publishOdometry(time);
  }
  if (imu_due) {
    publishImu(time);
  }
  if (joint_states_due) {
    publishJointStates(time);
  }
  if (scan_due) {
    publishScan(time);
  }
}

void Nav2dSim::publishOdometry(const hypha::CycleTime& time)
{
  const Pose2D&   odometry = robot_.odometry();
  nav_msgs::Odometry message;
  message.header.stamp = time.stamp;
  message.header.frame_id = frames_.odom;
  message.child_frame_id = frames_.base;
  message.pose.pose.position.x = odometry.x;
  message.pose.pose.position.y = odometry.y;
  message.pose.pose.orientation = quaternionOfYaw(odometry.yaw);
  message.pose.covariance = diagonal(covariances_.odom_pose);
  message.twist.twist.linear.x = robot_.linearVelocity();
  message.twist.twist.angular.z = robot_.angularVelocity();
  message.twist.covariance = diagonal(covariances_.odom_twist);
  odom.send(message);

  // the truth, in the map frame, when somebody wants it
  if (ground_truth.enabled()) {
    message.header.frame_id = frames_.map;
    message.pose.pose.position.x = robot_.pose().x;
    message.pose.pose.position.y = robot_.pose().y;
    message.pose.pose.orientation = quaternionOfYaw(robot_.pose().yaw);
    message.pose.covariance = {};
    message.twist.covariance = {};
    ground_truth.send(message);
  }
}

void Nav2dSim::publishImu(const hypha::CycleTime& time)
{
  sensor_msgs::Imu message;
  message.header.stamp = time.stamp;
  message.header.frame_id = frames_.imu;
  message.orientation = quaternionOfYaw(robot_.pose().yaw);
  message.orientation_covariance = diagonal(covariances_.imu_orientation);
  message.angular_velocity.z = robot_.angularVelocity();
  message.angular_velocity_covariance = diagonal(covariances_.imu_angular_velocity);
  // along the base: the change of the speed, across it: the centripetal acceleration, and
  // up: what holds the base against gravity
  message.linear_acceleration.x = robot_.linearAcceleration();
  message.linear_acceleration.y = robot_.linearVelocity() * robot_.angularVelocity();
  message.linear_acceleration.z = kGravity;
  message.linear_acceleration_covariance = diagonal(covariances_.imu_linear_acceleration);
  imu.send(message);
}

void Nav2dSim::publishJointStates(const hypha::CycleTime& time)
{
  sensor_msgs::JointState message;
  message.header.stamp = time.stamp;
  message.name = {left_wheel_joint_, right_wheel_joint_};
  message.position = {robot_.leftWheelPosition(), robot_.rightWheelPosition()};
  message.velocity = {robot_.leftWheelVelocity(), robot_.rightWheelVelocity()};
  joint_states.send(message);
}

void Nav2dSim::publishScan(const hypha::CycleTime& time)
{
  if (grid_ == nullptr) {
    HYPHA_LOG_WARN_THROTTLE(5.0, "no map yet: no scan");
    return;
  }
  // the laser in the map frame
  const Pose2D& base = robot_.pose();
  const double  cos_yaw = std::cos(base.yaw);
  const double  sin_yaw = std::sin(base.yaw);
  const double  laser_x = base.x + cos_yaw * laser_.mount.x - sin_yaw * laser_.mount.y;
  const double  laser_y = base.y + sin_yaw * laser_.mount.x + cos_yaw * laser_.mount.y;
  const double  laser_yaw = base.yaw + laser_.mount.yaw;

  const double increment = (laser_.angle_max - laser_.angle_min) / static_cast<double>(laser_.beams - 1);
  sensor_msgs::LaserScan message;
  message.header.stamp = time.stamp;
  message.header.frame_id = frames_.laser;
  message.angle_min = static_cast<float>(laser_.angle_min);
  message.angle_max = static_cast<float>(laser_.angle_max);
  message.angle_increment = static_cast<float>(increment);
  message.time_increment = 0.0F;  // every beam is cast at the instant of the step
  message.scan_time = static_cast<float>(1.0 / laser_.rate_hz);
  message.range_min = static_cast<float>(laser_.range_min);
  message.range_max = static_cast<float>(laser_.range_max);
  message.ranges.reserve(laser_.beams);
  for (size_t i = 0; i < laser_.beams; ++i) {
    const double angle = laser_yaw + laser_.angle_min + static_cast<double>(i) * increment;
    const std::optional<double> hit = grid_->raycast(laser_x, laser_y, angle, laser_.range_max);
    // REP 117: a wall nearer than range_min is -infinity (too close), nothing in range is +infinity
    float range = std::numeric_limits<float>::infinity();
    if (hit.has_value()) {
      range = *hit >= laser_.range_min ? static_cast<float>(*hit) : -std::numeric_limits<float>::infinity();
    }
    message.ranges.push_back(range);
  }
  scan.send(message);
}

}  // namespace nav2d_sim
