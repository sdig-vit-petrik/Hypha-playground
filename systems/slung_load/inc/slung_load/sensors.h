#pragma once

/// @file
/// Sensors: what an aircraft and the load can measure of the plant. Without noise they say the truth.

#include "slung_load/measurements.h"
#include "slung_load/plant.h"
#include "slung_load/random.h"

namespace slung_load {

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
  std::optional<Lie>           cell_;
  Random                       random_;
  std::array<Vec3, kUavs + 1> gyro_bias_, accelerometer_bias_;

  // what is off only in a harsh world, drawn apart so that all else stays as it was
  Harsh                      harsh_;
  Random                     harsh_random_;
  std::array<Vec3, kUavs>   wander_;
  std::array<double, kUavs> range_off_;
  std::array<Rotors, kUavs> speed_part_;
};

}  // namespace slung_load
