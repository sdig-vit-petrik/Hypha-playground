#pragma once

/// @file
/// UavController: takes one aircraft along its trajectory by the speeds of its four rotors.

#include "slung_load/trajectory.h"

#include <array>
#include <optional>
#include <vector>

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

/// What tells how much the rotors and the wind really push.
struct Felt
{
  Vec3   accelerometer;  ///< m/s^2, body
  Rotors rotor_speeds;   ///< rad/s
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

  /// A new trajectory. It is flown from its start on; it replaces those that would start at the same time or later.
  void follow(const HookTrajectory& trajectory);

  /// What it flies when no new trajectory starts for half a second: its own part of the plan, the whole of it. It goes over to
  /// that smoothly, and to another one that comes while it is alone; back to trajectories as soon as one starts. A flight
  /// never begins with it.
  void own(const HookTrajectory& path);
  bool alone() const
  {
    return alone_;
  }

  /// The thrusts of the rotors; nothing before there is a trajectory. @p tension is the measured one; without one
  /// the planned counts. From what is @p felt it learns how strong the rotors are and how the wind pushes.
  std::optional<Rotors> step(double time, const UavState& state, std::optional<double> tension, const std::optional<Felt>& felt = {});

private:
  void take(const HookTrajectory& path);
  void learn(double time, const UavState& state, const Vec3& pull, const Felt& felt);

  Vehicle   vehicle_;
  UavGains  gains_;
  WholeBody body_;
  /// Those that have not started, the earliest first. More than one: the next can arrive before the one before it starts.
  std::vector<HookTrajectory> next_;
  HookTrajectory                now_;    ///< that is flown
  std::optional<HookTrajectory> own_;
  bool                          alone_{false}, over_{false};  ///< over_: it is on its way to own_, or there

  double                thrust_factor_{1.0};   ///< what the rotors give, against the file
  Vec3                  push_{Vec3::Zero()};   ///< N, world: what neither rotors nor cable explain
  std::optional<double> learnt_;               ///< the time up to which they are learnt
};

}  // namespace slung_load
