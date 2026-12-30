#pragma once

/// @file
/// Course: how the net is to be held from now on, as a chain of quintics.

#include "play_catch/formation.h"

#include "slung_load/hook_trajectory.h"

#include <vector>

namespace play_catch {

/// Of the centre of mass of an aircraft. The pull is not used.
using Path = slung_load::HookTrajectory;

struct Motion
{
  Pose pose, velocity, acceleration;
};

class Course
{
public:
  /// From @p from at the time @p start on; without any leg it stays at its pose.
  Course(double start, const Motion& from) : start_(start), from_(from) {}

  /// Goes on to @p to, in @p length seconds.
  Course& to(const Motion& to, double length);
  /// And to @p there, however fast it is then: the least jerk that is there in time.
  Course& reach(const Pose& there, double length);

  /// And to @p there with that velocity.
  Course& pass(const Pose& there, const Pose& velocity, double length);
  /// And in @p length seconds comes to that velocity, wherever that is, held as before.
  Course& carry(const Vec3& velocity, double length);
  /// And comes to rest in @p length seconds, wherever that is, with the lean and the radius of @p held. Up and down it already
  /// does after @p up_length.
  Course& rest(double length, const Pose& held, double up_length = 1e9);

  Motion at(double time) const;
  /// The most that the hooks' middle is accelerated from its start on, m/s^2.
  double hardest() const;
  double start() const
  {
    return start_;
  }
  double end() const
  {
    return legs_.empty() ? start_ : legs_.back().end;
  }

private:
  struct Leg
  {
    double begin, end;
    Motion from, to;
  };
  const Motion& last() const
  {
    return legs_.empty() ? from_ : legs_.back().to;
  }

  double           start_;
  Motion           from_;
  std::vector<Leg> legs_;
};

/// The path of aircraft @p i on that course, from a little before the time @p from until @p length seconds after it, by the
/// account of that aircraft, which says that it is @p too_high.
Path pathOf(const Setup& setup, const Course& course, int i, double from, double length, double too_high = 0.0);

}  // namespace play_catch
