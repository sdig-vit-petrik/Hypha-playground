#include "slung_load/load_filter.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace slung_load {

namespace {

constexpr double kGapMost = 0.1;  // s, between two samples of the IMU
constexpr double kAgeMost = 0.2;  // s, of what is known of an aircraft
constexpr double kTaut = 1.0;     // N

// How far the start may be off: a load that hangs still below its aircraft.
constexpr double kStartPosition = 0.1, kStartVelocity = 0.1, kStartTurn = 0.1, kStartRate = 0.1;
constexpr double kStartMass = 0.1;  // of the mass

constexpr double kGyroWalk = 1e-4, kAccelerometerWalk = 1e-3, kMassWalk = 1e-3;  // per root second
constexpr double kWindTime = 10.0;                                               // s, in which a wind is forgotten
const Vec3       kWind(2.5, 2.5, 0.5);                                           // m/s, how strong one is
constexpr double kSpinUp = 2.0;  // rad/s^2, that the torques of the cables leave open at each sample
constexpr double kForce = 0.4;   // m/s^2, by which the forces fail to add up: load cells, and directions of the cables
constexpr double kLength = 0.05; // m, a cable against the file, and the positions of its ends: neither averages out
constexpr double kStretch = 0.3; // of the stretch, for a stiffness that is not that of the file

}  // namespace

LoadFilter::Estimate LoadFilter::Estimate::moved(const Error& by) const
{
  Estimate x = *this;
  x.position += by.segment<3>(0);
  x.velocity += by.segment<3>(3);
  x.attitude = (turnBy(by.segment<3>(6)) * attitude).normalized();
  x.rate += by.segment<3>(9);
  x.gyro_bias += by.segment<3>(12);
  x.accelerometer_bias += by.segment<3>(15);
  x.wind += by.segment<3>(18);
  x.mass += by[21];
  return x;
}

LoadFilter::Estimate::Error LoadFilter::Estimate::from(const Estimate& other) const
{
  Error error;
  error << position - other.position, velocity - other.velocity, rotationVector(attitude * other.attitude.conjugate()),
    rate - other.rate, gyro_bias - other.gyro_bias, accelerometer_bias - other.accelerometer_bias, wind - other.wind,
    mass - other.mass;
  return error;
}

void LoadFilter::uav(int i, double time, const UavState& state)
{
  if (std::isfinite(time) && state.position.allFinite() && state.velocity.allFinite() && state.attitude.coeffs().allFinite() &&
      state.rate.allFinite()) {
    aircraft_[i].time = time;
    aircraft_[i].state = state;
  }
}

void LoadFilter::tension(int i, double newtons)
{
  if (std::isfinite(newtons)) {
    aircraft_[i].tension = std::max(0.0, newtons);
  }
}

LoadFilter::Hook LoadFilter::uavHook(int i) const
{
  const UavState& uav = aircraft_[i].state;
  const Vec3      lever = uav.attitude * vehicle_.uav_hook;
  const Vec3      velocity = uav.velocity + (uav.attitude * uav.rate).cross(lever);
  return {uav.position + lever + (*time_ - *aircraft_[i].time) * velocity, velocity};
}

LoadFilter::Hook LoadFilter::loadHook(const Estimate& x, int i) const
{
  const Vec3 lever = x.attitude * vehicle_.load_hooks[i];
  return {x.position + lever, x.velocity + (x.attitude * x.rate).cross(lever)};
}

Vec3 LoadFilter::pull(const Estimate& x, int i) const
{
  const Vec3 along = uavHook(i).position - loadHook(x, i).position;
  return *aircraft_[i].tension / std::max(along.norm(), 0.1) * along;
}

bool LoadFilter::start(const Imu& sample)
{
  if (!std::ranges::all_of(aircraft_, [&](const Aircraft& a) { return a.time && a.tension && std::abs(*time_ - *a.time) < kGapMost; })) {
    return false;
  }
  Vec3 middle = Vec3::Zero(), velocity = Vec3::Zero();
  for (int i = 0; i < kUavs; ++i) {
    middle += uavHook(i).position / kUavs;
    velocity += uavHook(i).velocity / kUavs;
  }
  // turned so that its hooks point at the aircraft, and as far below them as the cables reach
  double sine = 0, cosine = 0, below = 0;
  for (int i = 0; i < kUavs; ++i) {
    const Vec3   out = uavHook(i).position - middle, hook = vehicle_.load_hooks[i];
    const double off = std::atan2(out.y(), out.x()) - std::atan2(hook.y(), hook.x());
    sine += std::sin(off);
    cosine += std::cos(off);
    const double sideways = out.head<2>().norm() - hook.head<2>().norm();
    below += std::sqrt(std::max(0.0, vehicle_.cable_length * vehicle_.cable_length - sideways * sideways)) / kUavs + hook.z() / kUavs;
  }
  Estimate x;
  x.velocity = velocity;
  x.position = middle - Vec3(0, 0, below);
  const Eigen::Quaterniond level = Eigen::Quaterniond::FromTwoVectors(sample.accelerometer, Vec3::UnitZ());
  x.attitude = turnBy(Vec3(0, 0, std::atan2(sine, cosine))) * level;
  x.rate = sample.gyro;
  x.mass = vehicle_.load_mass;
  Estimate::Error deviation;
  deviation << Vec3::Constant(kStartPosition), Vec3::Constant(kStartVelocity), Vec3::Constant(kStartTurn),
    Vec3::Constant(kStartRate), Vec3::Constant(vehicle_.noise.gyro_bias), Vec3::Constant(vehicle_.noise.accelerometer_bias), kWind,
    kStartMass * vehicle_.load_mass;
  estimate_.x = x;
  estimate_.p = deviation.cwiseAbs2().asDiagonal();
  return true;
}

void LoadFilter::imu(double time, const Imu& sample)
{
  if (!std::isfinite(time) || !sample.gyro.allFinite() || !sample.accelerometer.allFinite()) {
    return;
  }
  const double dt = time_ ? time - *time_ : 0.0;
  if (time_ && dt <= 0.0 && dt > -kGapMost) {
    return;
  }
  time_ = time;
  if (!started_ || std::abs(dt) > kGapMost) {
    started_ = start(sample);
    return;
  }

  const double    keep = std::exp(-dt / kWindTime);
  Estimate::Error noise;
  noise << Vec3::Constant(1e-10), Vec3::Constant(std::pow(vehicle_.noise.accelerometer * dt, 2)), Vec3::Constant(1e-12),
    Vec3::Constant(std::pow(kSpinUp * dt, 2)), Vec3::Constant(kGyroWalk * kGyroWalk * dt),
    Vec3::Constant(kAccelerometerWalk * kAccelerometerWalk * dt), (1 - keep * keep) * kWind.cwiseAbs2(), kMassWalk * kMassWalk * dt;
  estimate_.predict(
    [&](Estimate x) {
      Vec3 torque = -x.rate.cross(vehicle_.load_inertia.cwiseProduct(x.rate));
      for (int i = 0; i < kUavs; ++i) {
        torque += vehicle_.load_hooks[i].cross(x.attitude.conjugate() * pull(x, i));
      }
      const Vec3 half = 0.5 * dt * x.rate;
      const Vec3 acceleration = x.attitude * turnBy(half) * (sample.accelerometer - x.accelerometer_bias) - Vec3(0, 0, vehicle_.gravity);
      x.position += dt * x.velocity + 0.5 * dt * dt * acceleration;
      x.velocity += dt * acceleration;
      x.attitude = (x.attitude * turnBy(2 * half)).normalized();
      x.rate += dt * torque.cwiseQuotient(vehicle_.load_inertia);
      x.wind *= keep;
      return x;
    },
    noise);

  Eigen::Matrix<double, 6, 1> deviation;
  deviation << Vec3::Constant(vehicle_.noise.gyro), Vec3::Constant(kForce);
  estimate_.correct<6>(
    [&](const Estimate& x) {
      Vec3 force = vehicle_.drag(vehicle_.load_area, x.velocity, x.wind);
      for (int i = 0; i < kUavs; ++i) {
        force += pull(x, i);
      }
      Eigen::Matrix<double, 6, 1> residual;
      residual << sample.gyro - x.gyro_bias - x.rate,
        sample.accelerometer - x.accelerometer_bias - x.attitude.conjugate() * force / x.mass;
      return residual;
    },
    deviation);
}

void LoadFilter::range(int i, double metres)
{
  if (!started_ || !std::isfinite(metres)) {
    return;
  }
  const double                tension = *aircraft_[i].tension, stretch = tension / vehicle_.cable_stiffness;
  Eigen::Matrix<double, 2, 1> deviation(vehicle_.noise.range, tension > kTaut ? std::hypot(kLength, kStretch * stretch) : 1e3);
  estimate_.correct<2>(
    [&](const Estimate& x) {
      const double length = (loadHook(x, i).position - uavHook(i).position).norm();
      return Eigen::Matrix<double, 2, 1>(metres - length, vehicle_.cable_length + stretch - length);
    },
    deviation);
}

std::optional<State> LoadFilter::formation() const
{
  if (!started_ || !std::ranges::all_of(aircraft_, [&](const Aircraft& a) { return std::abs(*time_ - *a.time) < kAgeMost; })) {
    return std::nullopt;
  }
  const Estimate& x = estimate_.x;
  State           result = State::Zero();
  result.segment<3>(at::position) = x.position;
  result.segment<4>(at::attitude) << x.attitude.w(), x.attitude.vec();
  result.segment<3>(at::velocity) = x.velocity;
  result.segment<3>(at::body_rate) = x.rate;
  for (int i = 0; i < kUavs; ++i) {
    const Hook   load = loadHook(x, i), uav = uavHook(i);
    const Vec3   along = load.position - uav.position;
    const double length = std::max(along.norm(), 0.1);
    result.segment<3>(at::cable(i)) = along / length;
    result.segment<3>(at::cable_rate(i)) = along.cross(load.velocity - uav.velocity) / (length * length);
    result[at::tension(i)] = *aircraft_[i].tension;
  }
  return result;
}

}  // namespace slung_load
