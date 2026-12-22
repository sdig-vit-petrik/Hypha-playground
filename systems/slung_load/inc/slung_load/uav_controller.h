#pragma once

/// @file
/// UavController: takes one aircraft along its trajectory by the speeds of its four rotors.

#include "slung_load/trajectory.h"

#include <array>
#include <optional>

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

struct UavGains
{
  double position, velocity;    ///< 1/s^2, 1/s
  double tilt, tilt_rate;       ///< 1/s^2, 1/s
  double heading, heading_rate; ///< 1/s^2, 1/s
};

class UavController
{
public:
  UavController(const Vehicle& vehicle, const UavGains& gains) : vehicle_(vehicle), gains_(gains), body_(vehicle) {}

  /// A new trajectory. The one in force is flown until this one starts.
  void follow(const HookTrajectory& trajectory);

  /// The thrusts of the rotors; nothing before there is a trajectory. @p tension is the measured one; without one
  /// the planned counts.
  std::optional<Rotors> step(double time, const UavState& state, std::optional<double> tension);

private:
  Vehicle                       vehicle_;
  UavGains                      gains_;
  WholeBody                     body_;
  std::optional<HookTrajectory> next_;
};

}  // namespace slung_load
