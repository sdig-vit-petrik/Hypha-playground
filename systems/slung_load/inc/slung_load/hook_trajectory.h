#pragma once

/// @file
/// The path that one aircraft is to fly.

#include "slung_load/state.h"

#include <vector>

namespace slung_load {

/// The path of the hook of one aircraft, with a cable that does not stretch. How far it stretches follows from the pull.
struct HookTrajectory
{
  struct Knot
  {
    Vec3 position, velocity, acceleration;
    Vec3 pull;  ///< of the cable on the aircraft
  };
  double            start{0.0};
  double            step{0.0};
  std::vector<Knot> knots;

  double end() const
  {
    return start + step * static_cast<double>(knots.size() - 1);
  }
  /// Between two knots the path is the polynomial that has position, velocity and acceleration of both; past either
  /// end the last knot stands still.
  Knot at(double time) const;
  /// How fast the pull changes at that time.
  Vec3 pullRate(double time) const;
};

}  // namespace slung_load
