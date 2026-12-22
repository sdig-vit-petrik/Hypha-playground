#pragma once

/// @file
/// What the sensors say, as the filters take it.

#include "slung_load/state.h"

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

}  // namespace slung_load
