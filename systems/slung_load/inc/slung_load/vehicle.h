#pragma once

/// @file
/// Vehicle: the values of config/vehicle.toml that the nodes use.

#include "slung_load/state.h"

#include <array>
#include <numbers>
#include <string>

namespace slung_load {

/// RMS per axis and sample, and of the biases that stay for a flight.
struct SensorNoise
{
  double gyro, gyro_bias, accelerometer, accelerometer_bias, position, velocity, heading, range, tension;
};

/// What a flight has that no file knows.
struct Outside
{
  double load_mass;
  Vec3   wind{Vec3::Zero()};
};

struct Vehicle
{
  double              gravity;
  double              load_mass;
  Vec3                load_inertia;
  Eigen::Quaterniond  load_lies{Eigen::Quaterniond::Identity()};  ///< its attitude when it lies as the file has it: its frame is that of its principal axes
  std::array<Vec3, 4> load_hooks;  ///< in the frame of the load
  double              uav_mass;
  Vec3                uav_inertia;
  Vec3                uav_hook;    ///< from the centre of mass, below it
  double              cable_length, cable_stiffness, cable_damping;
  double              arm, rotor_radius, rotor_max, yaw_ratio, rotor_speed_max;
  double              rotor_lag;                             ///< s
  double              air_density, load_area, uav_area;
  SensorNoise         noise;

  /// @throws hypha::ConfigError for a file or a value that is missing or wrong.
  static Vehicle load(const std::string& path);

  /// From the hook up to the centre of mass, along the aircraft's z.
  double lever() const
  {
    return -uav_hook.z();
  }
  /// Of all four rotors.
  double discArea() const
  {
    return 4 * std::numbers::pi * rotor_radius * rotor_radius;
  }
  /// From the tip of a rotor to that of the opposite one: two aircraft whose middles are nearer can touch.
  double span() const
  {
    return 2 * (arm + rotor_radius);
  }
  double thrustOf(double speed) const
  {
    return rotor_max * speed * speed / (rotor_speed_max * rotor_speed_max);
  }
  double speedOf(double thrust) const;
  /// The load of the file, in still air.
  Outside still() const
  {
    return {load_mass};
  }
  /// The force of the air on a body of the drag area @p area, at @p velocity in the wind @p wind.
  Vec3 drag(double area, const Vec3& velocity, const Vec3& wind) const
  {
    const Vec3 against = wind - velocity;
    return 0.5 * air_density * area * against.norm() * against;
  }
};

}  // namespace slung_load
