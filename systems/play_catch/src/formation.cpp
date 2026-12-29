#include "play_catch/formation.h"

#include "slung_load/error_state.h"

namespace play_catch {

Vec3 placeOf(const Setup& setup, const Pose& pose, int i)
{
  const Vec3 out = slung_load::turnBy(Vec3(-pose.lean.y(), pose.lean.x(), 0)) * Setup::cornerDirection(i);
  return pose.middle + pose.radius * out - setup.aircraft.uav_hook;
}

double tautRadius(const Setup& setup)
{
  return setup.net.corner() + setup.net.string;
}

}  // namespace play_catch
