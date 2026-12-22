#include "slung_load/load_filter.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace slung_load {

namespace {

constexpr double kGapMost = 0.3;     // s, between two samples of the IMU
constexpr double kStepMost = 0.005;  // s, in which a gap is bridged
constexpr double kAgeMost = 0.05;    // s, of an odometry, a tension or a range
constexpr double kSmooth = 0.01;     // s, over which the acceleration of an aircraft is taken
constexpr double kAloneMost = 0.2;   // s, on the IMU alone, for which the formation is still given
constexpr double kStill = 0.5;       // m/s, and
constexpr double kStillForce = 1.0;  // m/s^2 from gravity: what counts as hanging still
constexpr double kLost = 0.5;        // m, and rad: it does not know where the load is
constexpr double kOffMost = 5.0;     // deviations, of a range that is believed
constexpr double kLengthsEvery = 0.02;  // s
constexpr double kTaut = 1.0;     // N

// How far the start may be off: a load that hangs still below its aircraft.
constexpr double kStartPosition = 0.1, kStartVelocity = 0.1, kStartTurn = 0.1, kStartRate = 0.1;
constexpr double kStartMass = 0.1;  // of the mass

constexpr double kGyroWalk = 1e-4, kAccelerometerWalk = 1e-3, kMassWalk = 1e-3;  // per root second
constexpr double kWindTime = 10.0;                                               // s, in which a wind is forgotten
const Vec3       kWind(2.5, 2.5, 0.5);                                           // m/s, how strong one is
constexpr double kSpinUp = 2.0;  // rad/s^2, that the torques of the cables leave open at each sample
constexpr double kSpinUpAlone = 20.0;              // rad/s^2, without the torques
constexpr double kGuessedForce = 1.0, kGuessedRate = 0.3;  // m/s^2, rad/s: a sample between two others
constexpr double kForce = 0.4;   // m/s^2, by which the forces fail to add up: load cells, and directions of the cables
constexpr double kExplained = 1.0;  // m/s^2 that errors of the model leave open at most: beyond it, something pushes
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
  if (newer(aircraft_[i].time, time) && state.position.allFinite() && state.velocity.allFinite() && state.attitude.coeffs().allFinite() &&
      state.rate.allFinite()) {
    Aircraft&  a = aircraft_[i];
    const Vec3 lever = state.attitude * vehicle_.uav_hook, velocity = state.velocity + (state.attitude * state.rate).cross(lever);
    if (const double since = a.time ? time - *a.time : kAgeMost; since < kAgeMost) {
      a.hook.acceleration += since / (since + kSmooth) * ((velocity - a.hook.velocity) / since - a.hook.acceleration);
    } else {
      a.hook.acceleration.setZero();
    }
    a.hook.position = state.position + lever;
    a.hook.velocity = velocity;
    a.time = time;
  }
}

void LoadFilter::tension(int i, double time, double newtons)
{
  // no aircraft pulls twice as hard as its rotors
  if (newer(aircraft_[i].tension_time, time) && std::abs(newtons) < 2 * 4 * vehicle_.rotor_max) {
    aircraft_[i].tension_time = time;
    aircraft_[i].tension = std::max(0.0, newtons);
  }
}

bool LoadFilter::heard(int i) const
{
  const Aircraft& a = aircraft_[i];
  return a.time && a.tension_time && std::abs(*time_ - *a.time) < kAgeMost && std::abs(*time_ - *a.tension_time) < kAgeMost;
}

LoadFilter::Hook LoadFilter::uavHook(int i) const
{
  const Hook&  a = aircraft_[i].hook;
  const double age = *time_ - *aircraft_[i].time;
  return {a.position + age * a.velocity + 0.5 * age * age * a.acceleration, a.velocity + age * a.acceleration, a.acceleration};
}

LoadFilter::Hook LoadFilter::loadHook(const Estimate& x, int i) const
{
  const Vec3 lever = x.attitude * vehicle_.load_hooks[i];
  return {x.position + lever, x.velocity + (x.attitude * x.rate).cross(lever)};
}

Vec3 LoadFilter::pull(const Estimate& x, int i) const
{
  const Vec3 along = uavHook(i).position - loadHook(x, i).position;
  return aircraft_[i].tension / std::max(along.norm(), 0.1) * along;
}

bool LoadFilter::start(const Imu& sample)
{
  for (int i = 0; i < kUavs; ++i) {
    if (!heard(i) || uavHook(i).velocity.norm() > kStill) {
      return false;
    }
  }
  if (std::abs(sample.accelerometer.norm() - vehicle_.gravity) > kStillForce) {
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
  complete_ = *time_;
  return true;
}

void LoadFilter::imu(double time, const Imu& sample)
{
  if (!std::isfinite(time) || !sound(sample)) {
    return;
  }
  const double from = time_.value_or(time), gap = time - from;
  if (time_ && gap <= 0.0 && gap > -kGapMost) {
    return;
  }
  if (!started_ || std::abs(gap) > kGapMost) {
    time_ = time;
    started_ = this->start(sample);
  } else {
    const int steps = static_cast<int>(std::ceil(gap / kStepMost - 1e-6));
    for (int k = 1; k < steps; ++k) {
      const double part = static_cast<double>(k) / steps;
      this->advance(from + part * gap,
                    {last_.gyro + part * (sample.gyro - last_.gyro),
                     last_.accelerometer + part * (sample.accelerometer - last_.accelerometer)},
                    true);
    }
    this->advance(time, sample, false);
    this->lengths();
    started_ = estimate_.p.topLeftCorner<3, 3>().trace() < kLost * kLost && estimate_.p.block<3, 3>(6, 6).trace() < kLost * kLost;
  }
  last_ = sample;
}

void LoadFilter::advance(double time, const Imu& sample, bool guessed)
{
  const double dt = time - *time_;
  time_ = time;
  // without all four pulls nothing is known of the torques and the forces
  const bool complete = !guessed && this->heard(0) && this->heard(1) && this->heard(2) && this->heard(3);
  if (complete) {
    complete_ = time;
  }

  const double    keep = std::exp(-dt / kWindTime);
  Estimate::Error noise;
  noise << Vec3::Constant(1e-10), Vec3::Constant(std::pow((guessed ? kGuessedForce : vehicle_.noise.accelerometer) * dt, 2)),
    Vec3::Constant(1e-12), Vec3::Constant(std::pow((complete ? kSpinUp : kSpinUpAlone) * dt, 2)),
    Vec3::Constant(kGyroWalk * kGyroWalk * dt), Vec3::Constant(kAccelerometerWalk * kAccelerometerWalk * dt),
    (1 - keep * keep) * kWind.cwiseAbs2(), kMassWalk * kMassWalk * dt;
  estimate_.predict(
    [&](Estimate x) {
      Vec3 torque = -x.rate.cross(vehicle_.load_inertia.cwiseProduct(x.rate));
      for (int i = 0; complete && i < kUavs; ++i) {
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

  estimate_.correct<3>([&](const Estimate& x) { return Vec3(sample.gyro - x.gyro_bias - x.rate); },
                       Vec3::Constant(guessed ? kGuessedRate : vehicle_.noise.gyro));
  if (complete) {
    const auto unexplained = [&](const Estimate& x) {
      Vec3 force = vehicle_.drag(vehicle_.load_area, x.velocity, x.wind);
      for (int i = 0; i < kUavs; ++i) {
        force += pull(x, i);
      }
      return Vec3(sample.accelerometer - x.accelerometer_bias - x.attitude.conjugate() * force / x.mass);
    };
    // a push is not in the model, and must not become a wind: the further off the forces are, the less they say
    const double off = unexplained(estimate_.x).norm();
    estimate_.correct<3>(unexplained, Vec3::Constant(kForce * std::max(1.0, std::pow(off / kExplained, 4))));
  }
}

void LoadFilter::lengths()
{
  if (std::abs(*time_ - lengths_) < kLengthsEvery - 1e-6) {
    return;
  }
  lengths_ = *time_;
  for (int i = 0; i < kUavs; ++i) {
    const double stretch = aircraft_[i].tension / vehicle_.cable_stiffness;
    if (this->heard(i) && aircraft_[i].tension > kTaut) {
      estimate_.correct<1>(
        [&](const Estimate& x) {
          return Eigen::Matrix<double, 1, 1>(vehicle_.cable_length + stretch - (loadHook(x, i).position - uavHook(i).position).norm());
        },
        Eigen::Matrix<double, 1, 1>(std::hypot(kLength, kStretch * stretch)));
    }
  }
}

void LoadFilter::range(int i, double time, double metres)
{
  Aircraft& a = aircraft_[i];
  if (!started_ || !std::isfinite(metres) || !newer(a.range_time, time) || !(std::abs(*time_ - time) < kAgeMost) ||
      !(std::abs(*time_ - *a.time) < kAgeMost)) {
    return;
  }
  a.range_time = time;
  // one that is refused is not missed: the length of the taut cable says nearly the same
  estimate_.correct<1>(
    [&](const Estimate& x) {
      return Eigen::Matrix<double, 1, 1>(metres - (loadHook(x, i).position - uavHook(i).position).norm());
    },
    Eigen::Matrix<double, 1, 1>(vehicle_.noise.range), kOffMost);
}

std::optional<State> LoadFilter::formation() const
{
  if (!started_ || *time_ - complete_ > kAloneMost) {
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
    result[at::tension(i)] = aircraft_[i].tension;
  }
  return result;
}

}  // namespace slung_load
