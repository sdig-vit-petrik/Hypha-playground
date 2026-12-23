#pragma once

/// @file
/// Formation: where the three aircraft are for a net that is held so.

#include "play_catch/setup.h"

namespace play_catch {

/// How the net is held.
struct Pose
{
  Vec3   middle{Vec3::Zero()};  ///< of the three hooks
  Vec2   lean{Vec2::Zero()};    ///< rad: how far, and to which side, the normal of their plane leans
  double radius{0.0};           ///< of the circle on which the hooks are, m: small lets the net hang loose

  Pose operator+(const Pose& other) const
  {
    return {middle + other.middle, lean + other.lean, radius + other.radius};
  }
  Pose operator*(double factor) const
  {
    return {factor * middle, factor * lean, factor * radius};
  }
  Pose operator-(const Pose& other) const
  {
    return *this + other * -1.0;
  }
};

/// Where the centre of mass of aircraft @p i is then.
Vec3 placeOf(const Setup& setup, const Pose& pose, int i);

/// The radius at which the strings and the level net are straight.
double tautRadius(const Setup& setup);

}  // namespace play_catch
