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

  /// Without a load cell: how strong the rotors of aircraft i are thought to be, by their calibration.
  double strength(int i) const
  {
    return known_[i] * plant_.thrustFactor(i);
  }

private:
  Imu imu(int body);

  const Plant&                 plant_;
  SensorNoise                  noise_;
  std::optional<Lie>           cell_;
  Effects                      effects_;
  std::array<Vec3, kUavs>      drift_;
  Vec3                         common_{Vec3::Zero()};
  std::array<double, kUavs>    known_;
  Random                       random_;
  std::array<Vec3, kUavs + 1> gyro_bias_, accelerometer_bias_;
};

}  // namespace slung_load
