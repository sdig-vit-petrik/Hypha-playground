#include "slung_load/uav_filter.h"

#include <cmath>
#include <numbers>

namespace slung_load {

namespace {

constexpr double kGapMost = 0.1;       // s, between two samples of the IMU
constexpr double kSlow = 0.01;         // s from one sample to the next, from which on it is a gap, in which
constexpr double kGapForce = 5.0, kGapRate = 2.0;  // m/s^2 and rad/s may have been anything of this size
constexpr double kOffMost = 5.0;       // deviations, of a fix that is believed at once
constexpr int    kRefuseMost = 10;     // in a row
constexpr double kElsewhere = 10.0, kElsewhereVelocity = 5.0;  // m, m/s: how far off the estimate may be if so many say so
constexpr double kFixAge = 0.1;        // s
constexpr double kStartTilt = 0.05;    // rad: the first sample is taken for gravity
constexpr double kLevelNose = 0.3;     // the horizontal part of the nose, below which a heading says nothing
constexpr double kGyroWalk = 1e-4, kAccelerometerWalk = 1e-3;  // of the biases, per root second

}  // namespace

UavFilter::Estimate UavFilter::Estimate::moved(const Error& by) const
{
  return {position + by.segment<3>(0), velocity + by.segment<3>(3), (turnBy(by.segment<3>(6)) * attitude).normalized(),
          gyro_bias + by.segment<3>(9), accelerometer_bias + by.segment<3>(12)};
}

UavFilter::Estimate::Error UavFilter::Estimate::from(const Estimate& other) const
{
  Error error;
  error << position - other.position, velocity - other.velocity, rotationVector(attitude * other.attitude.conjugate()),
    gyro_bias - other.gyro_bias, accelerometer_bias - other.accelerometer_bias;
  return error;
}

void UavFilter::imu(double time, const Imu& sample)
{
  if (!std::isfinite(time) || !sound(sample)) {
    return;
  }
  const double dt = time_ ? time - *time_ : 0.0;
  if (time_ && dt <= 0.0 && dt > -kGapMost) {
    return;
  }
  if (std::abs(dt) > kGapMost) {
    fixed_ = false;
  }
  time_ = time;
  last_ = sample;
  if (!fixed_) {
    return;
  }
  const double    force = dt > kSlow ? kGapForce : noise_.accelerometer, rate = dt > kSlow ? kGapRate : noise_.gyro;
  Estimate::Error noise;
  noise << Vec3::Constant(1e-10), Vec3::Constant(std::pow(force * dt, 2)), Vec3::Constant(std::pow(rate * dt, 2)),
    Vec3::Constant(kGyroWalk * kGyroWalk * dt), Vec3::Constant(kAccelerometerWalk * kAccelerometerWalk * dt);
  estimate_.predict(
    [&](Estimate x) {
      const Vec3 half = 0.5 * dt * (sample.gyro - x.gyro_bias);
      const Vec3 acceleration = x.attitude * turnBy(half) * (sample.accelerometer - x.accelerometer_bias) - Vec3(0, 0, gravity_);
      x.position += dt * x.velocity + 0.5 * dt * dt * acceleration;
      x.velocity += dt * acceleration;
      x.attitude = (x.attitude * turnBy(2 * half)).normalized();
      return x;
    },
    noise);
}

void UavFilter::fix(double time, const Fix& fix)
{
  if (!time_ || !newer(fix_time_, time) || !(std::abs(time - *time_) < kFixAge) || !fix.position.allFinite() || !fix.velocity.allFinite() || !std::isfinite(fix.heading)) {
    return;
  }
  fix_time_ = time;
  const double later = *time_ - time;
  if (!fixed_) {
    // level by gravity, then turned to the heading
    const Eigen::Quaterniond level = Eigen::Quaterniond::FromTwoVectors(last_.accelerometer, Vec3::UnitZ());
    const Vec3               nose = level * Vec3::UnitX();
    estimate_.x = {fix.position + later * fix.velocity, fix.velocity,
                   turnBy(Vec3(0, 0, fix.heading - std::atan2(nose.y(), nose.x()))) * level, Vec3::Zero(), Vec3::Zero()};
    Estimate::Error deviation;
    deviation << Vec3::Constant(noise_.position), Vec3::Constant(noise_.velocity), kStartTilt, kStartTilt, kStartTilt,
      Vec3::Constant(noise_.gyro_bias), Vec3::Constant(noise_.accelerometer_bias);
    estimate_.p = deviation.cwiseAbs2().asDiagonal();
    fixed_ = true;
    refused_ = 0;
    return;
  }
  Eigen::Matrix<double, 7, 1> deviation;
  const Vec3                  nose = estimate_.x.attitude * Vec3::UnitX();
  const bool                  headed = nose.head<2>().norm() > kLevelNose;
  deviation << Vec3::Constant(noise_.position), Vec3::Constant(noise_.velocity), headed ? noise_.heading : 1e3;
  const auto residual_of = [&](const Estimate& x) {
    const Vec3                  ahead = x.attitude * Vec3::UnitX();
    Eigen::Matrix<double, 7, 1> residual;
    residual << fix.position + later * x.velocity - x.position, fix.velocity - x.velocity,
      std::remainder(fix.heading - std::atan2(ahead.y(), ahead.x()), 2 * std::numbers::pi);
    return residual;
  };
  if (estimate_.correct<7>(residual_of, deviation, kOffMost)) {
    refused_ = 0;
  } else if (++refused_ == kRefuseMost) {
    refused_ = 0;
    estimate_.p.diagonal().head<3>().array() += kElsewhere * kElsewhere;
    estimate_.p.diagonal().segment<3>(3).array() += kElsewhereVelocity * kElsewhereVelocity;
    estimate_.correct<7>(residual_of, deviation);
  }
}

std::optional<UavState> UavFilter::state() const
{
  if (!fixed_) {
    return std::nullopt;
  }
  const Estimate& x = estimate_.x;
  return UavState{x.position, x.velocity, x.attitude, last_.gyro - x.gyro_bias};
}

}  // namespace slung_load
