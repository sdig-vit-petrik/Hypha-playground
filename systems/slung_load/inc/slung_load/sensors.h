#pragma once

/// @file
/// Sensors: what an aircraft and the load can measure of the plant. Without noise they say the truth.

#include "slung_load/plant.h"
#include "slung_load/random.h"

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

class Sensors
{
public:
  Sensors(const Plant& plant, const Vehicle& vehicle, const Effects& effects);

  // Each call is a sample, with a noise of its own.
  Imu    uavImu(int i);
  Imu    loadImu();
  Fix    fix(int i);
  double range(int i);    ///< between the two ends of cable i
  double tension(int i);  ///< of a load cell
  /// Of the rotors of aircraft i, rad/s. They are counted, not measured: there is no noise.
  Rotors rotorSpeeds(int i) const;

private:
  Imu imu(int body);

  const Plant&                 plant_;
  SensorNoise                  noise_;
  Random                       random_;
  std::array<Vec3, kUavs + 1> gyro_bias_, accelerometer_bias_;
};

}  // namespace slung_load
