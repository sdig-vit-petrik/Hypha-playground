#pragma once

/// @file
/// The four rotors of an aircraft, and where the aircraft is.

#include "slung_load/vehicle.h"

#include <Eigen/Geometry>

#include <array>

namespace slung_load {

using Rotors = std::array<double, 4>;  ///< front left, rear left, rear right, front right

/// Thrust along z and torque about x, y and z, from the thrusts of the rotors.
Eigen::Vector4d wrench(const Vehicle& vehicle, const Rotors& thrusts);

/// The thrusts of the rotors for a thrust and a torque, each between nothing and the most it can give. When they cannot
/// have both, the torque about z goes first, then the thrust; those about x and y last, and never their direction.
Rotors allocate(const Vehicle& vehicle, double thrust, const Vec3& torque);

struct UavState
{
  Vec3               position, velocity;  ///< of the centre of mass, world
  Eigen::Quaterniond attitude;            ///< body to world
  Vec3               rate;                ///< body
};

}  // namespace slung_load
