#pragma once

/// @file
/// What one aircraft is to fly: the path of its cable's hook, as the MPC sends it, and the motion of the whole aircraft that
/// takes its hook along that path.

#include "slung_load/formation_mpc.h"
#include "slung_load/hook_trajectory.h"
#include "slung_load/plan.h"
#include "slung_load/state.h"
#include "slung_load/vehicle.h"

#include <vector>

namespace slung_load {

/// The knot of aircraft @p i when the formation is in the state @p x.
HookTrajectory::Knot hookOf(const Vehicle& vehicle, const State& x, int i, const Outside& outside);

/// s after the start of its last path, without a newer one, an aircraft flies on alone. An MPC that comes back later than
/// that begins anew: the aircraft are no longer on what it had planned.
constexpr double kAlone = 0.5;

/// The path of that hook when the formation is on the plan, all of it, from the time @p start on.
HookTrajectory ownPath(const Vehicle& vehicle, const Plan& plan, double start, int i);

/// Leaves the path @p last at the time @p from and is on the path @p next after @p over seconds, to its end.
HookTrajectory goOver(const HookTrajectory& last, const HookTrajectory& next, double from, double over);

/// The motion of an aircraft, world frame. Its attitude is only a direction: nothing plans its heading.
struct Motion
{
  Vec3   centre, velocity, acceleration;  ///< of the centre of mass
  Vec3   up;                              ///< the aircraft's z, along which the rotors push
  Vec3   rate, spin_up;                   ///< that turn `up`; no part along it
  Vec3   pull;                            ///< of the cable on the aircraft
  double thrust;
};

/// Finds the motion that takes the hook along a path. The centre of mass is above the hook, so where it is depends on the
/// tilt, and the tilt on how the centre of mass accelerates: a pendulum standing on its end. Marched in time that
/// diverges; as one system over the whole path it is well posed (tools/slung_load/rotors.py does the same).
class WholeBody
{
public:
  explicit WholeBody(const Vehicle& vehicle) : vehicle_(vehicle) {}

  /// Takes a new path. Its motion starts with the tilt that the last one has at that time, so that it goes on smoothly.
  void follow(const HookTrajectory& path);
  bool empty() const
  {
    return up_.empty();
  }
  Motion at(double time) const;

private:
  Vehicle           vehicle_;
  HookTrajectory    path_;
  std::vector<Vec3> up_;  ///< every kGrid from the start of the path
};

}  // namespace slung_load
