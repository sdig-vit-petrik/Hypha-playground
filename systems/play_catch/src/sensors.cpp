#include "play_catch/sensors.h"

#include <cmath>

namespace play_catch {

Sensors::Sensors(const Plant& plant, const Setup& setup, const Effects& effects)
  : plant_(plant), setup_(setup), noise_(effects.noise ? setup.aircraft.noise : slung_load::SensorNoise{}),
    range_noise_(effects.noise ? setup.range_noise : 0.0), random_(effects.seed + 1000000),
    sight_noise_(effects.noise ? setup.sight_noise : 0.0), sight_random_(effects.seed + 4000000)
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
  for (double& bias : sight_bias_) {
    bias = effects.noise ? setup.sight_bias * sight_random_.normal() : 0.0;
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

namespace {

/// The newest that was measured at @p time or before.
template <class Sample>
std::optional<Sample> arrivedBy(std::deque<Sample>& underway, double time)
{
  std::optional<Sample> arrived;
  while (!underway.empty() && underway.front().time <= time + 1e-9) {
    arrived = underway.front();
    underway.pop_front();
  }
  return arrived;
}

}  // namespace

std::optional<TimedRanges> Sensors::ranges()
{
  const Vec3  ball = plant_.ball().position;
  TimedRanges sample{plant_.time(), {}};
  for (int s = 0; s < kStations; ++s) {
    sample.ranges[s] = (ball - setup_.stations[s]).norm() + range_bias_[s] + range_noise_ * random_.normal();
  }
  underway_.push_back(sample);
  return arrivedBy(underway_, plant_.time() - setup_.late);
}

std::optional<Sights> Sensors::sights()
{
  Sights sample{plant_.time(), {}};
  for (int i = 0; i < kAircraft; ++i) {
    for (int j = 0; j < kAircraft; ++j) {
      const Vec3 way = plant_.aircraft(j).position - plant_.aircraft(i).position;
      sample.up[i][j] = i == j ? 0.0 : std::atan2(way.z(), way.head<2>().norm()) + sight_bias_[i] + sight_noise_ * sight_random_.normal();
    }
  }
  pictures_.push_back(sample);
  return arrivedBy(pictures_, plant_.time() - setup_.sight_late);
}

}  // namespace play_catch
