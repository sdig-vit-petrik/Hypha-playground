#include "play_catch/sensors.h"

#include <cmath>

namespace play_catch {

Sensors::Sensors(const Plant& plant, const Setup& setup, const Effects& effects)
  : plant_(plant), setup_(setup), noise_(effects.noise ? setup.aircraft.noise : slung_load::SensorNoise{}),
    range_noise_(effects.noise ? setup.range_noise : 0.0), random_(effects.seed + 1000000)
{
  for (int i = 0; i < kAircraft; ++i) {
    gyro_bias_[i] = noise_.gyro_bias * random_.normal3();
    accelerometer_bias_[i] = noise_.accelerometer_bias * random_.normal3();
    wander_[i] = noise_.position * random_.normal3();
  }
  ball_bias_ = noise_.accelerometer_bias * random_.normal();
  for (double& bias : range_bias_) {
    bias = effects.noise ? setup.range_bias * random_.normal() : 0.0;
  }
}

slung_load::Imu Sensors::imu(int i)
{
  return {plant_.aircraft(i).rate + gyro_bias_[i] + noise_.gyro * random_.normal3(),
          plant_.specificForce(i) + accelerometer_bias_[i] + noise_.accelerometer * random_.normal3()};
}

slung_load::Fix Sensors::fix(int i)
{
  const double keep = std::exp(-kFixEvery / setup_.position_time);
  wander_[i] = keep * wander_[i] + noise_.position * std::sqrt(1.0 - keep * keep) * random_.normal3();
  const UavState state = plant_.aircraft(i);
  const Vec3     nose = state.attitude * Vec3::UnitX();
  return {state.position + wander_[i], state.velocity + noise_.velocity * random_.normal3(),
          std::atan2(nose.y(), nose.x()) + noise_.heading * random_.normal()};
}

double Sensors::ballPush()
{
  return (plant_.ballSpecificForce() + noise_.accelerometer * random_.normal3()).norm() + ball_bias_;
}

std::optional<TimedRanges> Sensors::ranges()
{
  const Vec3  ball = plant_.ball().position;
  TimedRanges sample{plant_.time(), {}};
  for (int s = 0; s < kStations; ++s) {
    sample.ranges[s] = (ball - setup_.stations[s]).norm() + range_bias_[s] + range_noise_ * random_.normal();
  }
  underway_.push_back(sample);
  std::optional<TimedRanges> arrived;
  while (!underway_.empty() && underway_.front().time <= plant_.time() - setup_.late + 1e-9) {
    arrived = underway_.front();
    underway_.pop_front();
  }
  return arrived;
}

}  // namespace play_catch
