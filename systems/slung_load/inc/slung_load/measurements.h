#pragma once

/// @file
/// What the sensors say, as the filters take it.

#include "slung_load/state.h"

#include <cmath>
#include <optional>

namespace slung_load {

struct Imu
{
  Vec3 gyro;           ///< rad/s, body
  Vec3 accelerometer;  ///< m/s^2, body: the acceleration less that of gravity
};

struct Fix
{
  Vec3   position, velocity;  ///< of the centre of mass, world
  double heading;             ///< of the nose, rad
};

/// Finite, and within what such an IMU can measure: 16 g and 2000 degrees per second.
inline bool sound(const Imu& sample)
{
  return sample.gyro.allFinite() && sample.accelerometer.allFinite() && sample.gyro.cwiseAbs().maxCoeff() < 35.0 &&
         sample.accelerometer.cwiseAbs().maxCoeff() < 160.0;
}

/// Of a later time than the last one, or of one so much earlier that the clock has started again.
inline bool newer(const std::optional<double>& last, double time)
{
  return std::isfinite(time) && (!last || time > *last || time < *last - 1.0);
}

}  // namespace slung_load
