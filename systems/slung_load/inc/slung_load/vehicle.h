#pragma once

/// @file
/// Vehicle: the values of config/vehicle.toml that the nodes use.

#include "slung_load/state.h"

#include <algorithm>
#include <array>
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
  std::array<Vec3, 4> load_hooks;  ///< in the frame of the load
  double              uav_mass;
  Vec3                uav_inertia;
  Vec3                uav_hook;    ///< from the centre of mass, below it
  double              cable_length, cable_stiffness, cable_damping;
  double              arm, rotor_max, yaw_ratio, rotor_speed_max;
  double              rotor_lag;                             ///< s
  double              rotor_radius{0.1375}, rotor_pitch{0.175};  ///< m, m for one turn
  double              rotor_turns{1005.0};                   ///< rad/s, the true speed at rotor_max
  double              air_density, load_area, uav_area;
  SensorNoise         noise;

  /// @throws hypha::ConfigError for a file or a value that is missing or wrong.
  static Vehicle load(const std::string& path);

  /// From the hook up to the centre of mass, along the aircraft's z.
  double lever() const
  {
    return -uav_hook.z();
  }
  double thrustOf(double speed) const
  {
    return rotor_max * speed * speed / (rotor_speed_max * rotor_speed_max);
  }
  double speedOf(double thrust) const;
  /// The part of its thrust that a rotor keeps in air that comes along its axis from above.
  double keeps(double speed, double inflow) const
  {
    const double pitch_speed = std::max(speed / rotor_speed_max, 0.2) * rotor_turns / 6.2832 * rotor_pitch;
    return std::clamp(1.0 - inflow / pitch_speed, 0.0, 1.5);
  }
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
