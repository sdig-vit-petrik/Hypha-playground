#pragma once

/// @file
/// Vehicle: the values of config/vehicle.toml that the nodes use.

#include "slung_load/state.h"

#include <array>
#include <string>

namespace slung_load {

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
};

}  // namespace slung_load
