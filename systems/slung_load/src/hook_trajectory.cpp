#include "slung_load/hook_trajectory.h"

#include <algorithm>

namespace slung_load {

HookTrajectory::Knot HookTrajectory::at(double time) const
{
  const double place = (time - start) / step;
  if (place <= 0 || place >= static_cast<double>(knots.size() - 1)) {
    Knot edge = place <= 0 ? knots.front() : knots.back();
    if (place > static_cast<double>(knots.size() - 1)) {
      edge.velocity.setZero();
      edge.acceleration.setZero();
    }
    return edge;
  }
  const auto   k = static_cast<size_t>(place);
  const double s = place - static_cast<double>(k), h = step;
  const Knot & a = knots[k], &b = knots[k + 1];
  // the quintic with these ends, as a cubic correction on top of the motion with the first knot's acceleration
  const Vec3 dp = b.position - (a.position + h * a.velocity + h * h / 2 * a.acceleration);
  const Vec3 dv = h * (b.velocity - (a.velocity + h * a.acceleration));
  const Vec3 da = h * h * (b.acceleration - a.acceleration);
  const Vec3 c3 = 10 * dp - 4 * dv + da / 2, c4 = -15 * dp + 7 * dv - da, c5 = 6 * dp - 3 * dv + da / 2;
  const double t = s * h, s2 = s * s, s3 = s2 * s;
  Knot         result;
  result.position = a.position + t * a.velocity + t * t / 2 * a.acceleration + s3 * (c3 + s * c4 + s2 * c5);
  result.velocity = a.velocity + t * a.acceleration + s2 / h * (3 * c3 + 4 * s * c4 + 5 * s2 * c5);
  result.acceleration = a.acceleration + s / (h * h) * (6 * c3 + 12 * s * c4 + 20 * s2 * c5);
  result.pull = (1 - s) * a.pull + s * b.pull;
  return result;
}

Vec3 HookTrajectory::pullRate(double time) const
{
  if (time < start || time >= end()) {
    return Vec3::Zero();
  }
  const auto k = std::min(static_cast<size_t>((time - start) / step), knots.size() - 2);
  return (knots[k + 1].pull - knots[k].pull) / step;
}

}  // namespace slung_load
