#include "slung_load/trajectory.h"

#include <algorithm>
#include <cmath>

namespace slung_load {

namespace {

constexpr double kGrid = 0.01;        // s, between two directions of a WholeBody
constexpr double kLeastThrust = 1.0;  // N: below it the direction of a thrust means nothing

}  // namespace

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

HookTrajectory::Knot hookOf(const Vehicle& vehicle, const State& x, int i, const Outside& outside)
{
  const State              dx = FormationMpc::derivative(x, Input::Zero(), outside);
  const Eigen::Quaterniond turn = attitude(x);
  const Vec3               lever = vehicle.load_hooks[i], w = part(x, at::body_rate), spin_up = part(dx, at::body_rate);
  const Vec3 s = part(x, at::cable(i)), r = part(x, at::cable_rate(i)), a = part(x, at::cable_acceleration(i));
  const Vec3 swing = w.cross(lever), s_dot = r.cross(s), s_ddot = a.cross(s) + r.cross(s_dot);
  return {part(x, at::position) + turn * lever - vehicle.cable_length * s,
          part(x, at::velocity) + turn * swing - vehicle.cable_length * s_dot,
          part(dx, at::velocity) + turn * (spin_up.cross(lever) + w.cross(swing)) - vehicle.cable_length * s_ddot,
          x[at::tension(i)] * s};
}

HookTrajectory ownPath(const Vehicle& vehicle, const Plan& plan, double start, int i)
{
  HookTrajectory path{start, FormationMpc::kStep, {}};
  const long     steps = std::max(1L, std::lround(plan.duration() / path.step));
  for (long k = 0; k <= steps; ++k) {
    path.knots.push_back(hookOf(vehicle, plan.state(static_cast<double>(k) * path.step), i, vehicle.still()));
  }
  return path;
}

HookTrajectory goOver(const HookTrajectory& last, const HookTrajectory& next, double from, double over)
{
  HookTrajectory path{from, FormationMpc::kStep, {}};
  const long     steps = std::lround(std::ceil(std::max(over, next.end() - from) / path.step));
  for (long k = 0; k <= steps; ++k) {
    const double               after = static_cast<double>(k) * path.step, s = std::min(1.0, after / over);
    const HookTrajectory::Knot a = last.at(from + after), b = next.at(from + after);
    // from 0 to 1, with its first two derivatives zero at both ends
    const double share = s * s * s * (10 - 15 * s + 6 * s * s), rate = 30 * s * s * (1 - s) * (1 - s) / over,
                 bend = 60 * s * (1 - s) * (1 - 2 * s) / (over * over);
    const Vec3 way = b.position - a.position, velocity = b.velocity - a.velocity;
    path.knots.push_back({a.position + share * way, a.velocity + share * velocity + rate * way,
                          a.acceleration + share * (b.acceleration - a.acceleration) + 2 * rate * velocity + bend * way,
                          a.pull + share * (b.pull - a.pull)});
  }
  return path;
}

void WholeBody::follow(const HookTrajectory& path)
{
  const bool goes_on = !empty();
  const Vec3 first = goes_on ? at(path.start).up : Vec3::Zero();
  path_ = path;

  // size * up = needed + lever * mass * up'', with `needed` the thrust if the hook were at the centre of mass
  const size_t        count = std::max<size_t>(2, std::lround((path.end() - path.start) / kGrid) + 1);
  const double        k = vehicle_.lever() * vehicle_.uav_mass / (kGrid * kGrid);
  std::vector<Vec3>   needed(count), right(count);
  std::vector<double> size(count), upper(count);
  up_.resize(count);
  for (size_t n = 0; n < count; ++n) {
    const auto hook = path_.at(path_.start + static_cast<double>(n) * kGrid);
    needed[n] = vehicle_.uav_mass * (hook.acceleration + Vec3(0, 0, vehicle_.gravity)) - hook.pull;
    size[n] = std::max(needed[n].norm(), kLeastThrust);
    up_[n] = needed[n].norm() > kLeastThrust ? Vec3(needed[n] / size[n]) : (n > 0 ? up_[n - 1] : Vec3::UnitZ());
  }
  for (int iteration = 0; iteration < 50; ++iteration) {
    // one banded system for the given sizes; at the end nothing bends, and at the start only when nothing came before
    upper[0] = 0;
    right[0] = goes_on ? first : Vec3(needed[0] / size[0]);
    for (size_t n = 1; n < count; ++n) {
      const bool   last = n + 1 == count;
      const double lower = last ? 0.0 : -k, middle = last ? size[n] : size[n] + 2 * k;
      const double pivot = middle - lower * upper[n - 1];
      upper[n] = last ? 0.0 : -k / pivot;
      right[n] = (needed[n] - lower * right[n - 1]) / pivot;
    }
    double change = 0;
    Vec3   next = Vec3::Zero();
    for (size_t n = count; n-- > 0;) {
      next = right[n] - upper[n] * next;
      const Vec3 up = next.norm() > 1e-6 ? next.normalized() : up_[n];
      change = std::max(change, (up - up_[n]).cwiseAbs().maxCoeff());
      up_[n] = up;
    }
    for (size_t n = 0; n < count; ++n) {
      const bool inside = n > 0 && n + 1 < count;
      const Vec3 bend = inside ? Vec3(k * (up_[n + 1] - 2 * up_[n] + up_[n - 1])) : Vec3::Zero();
      size[n] = std::max(up_[n].dot(needed[n] + bend), kLeastThrust);
    }
    if (change < 1e-6) {
      break;
    }
  }
}

Motion WholeBody::at(double time) const
{
  const double place = std::clamp((time - path_.start) / kGrid, 0.0, static_cast<double>(up_.size() - 1));
  const size_t k = std::min(static_cast<size_t>(place), up_.size() - 2);
  const double s = place - static_cast<double>(k);
  Vec3         turning = Vec3::Zero(), bending = Vec3::Zero();
  if (time <= path_.end()) {
    // the differences at the two knots around, between them in proportion; the ends have those of their neighbours
    const auto differences = [&](size_t n, double weight) {
      n = std::clamp<size_t>(n, 1, std::max<size_t>(up_.size() - 2, 1));
      if (up_.size() > 2) {
        turning += weight * (up_[n + 1] - up_[n - 1]) / (2 * kGrid);
        bending += weight * (up_[n + 1] - 2 * up_[n] + up_[n - 1]) / (kGrid * kGrid);
      }
    };
    differences(k, 1 - s);
    differences(k + 1, s);
  }
  const auto hook = path_.at(time);
  Motion     motion;
  motion.up = ((1 - s) * up_[k] + s * up_[k + 1]).normalized();
  motion.rate = motion.up.cross(turning);
  motion.spin_up = motion.up.cross(bending);
  motion.centre = hook.position - hook.pull / vehicle_.cable_stiffness + vehicle_.lever() * motion.up;
  motion.velocity = hook.velocity - path_.pullRate(time) / vehicle_.cable_stiffness + vehicle_.lever() * turning;
  motion.acceleration = hook.acceleration + vehicle_.lever() * bending;
  motion.pull = hook.pull;
  motion.thrust = (vehicle_.uav_mass * (motion.acceleration + Vec3(0, 0, vehicle_.gravity)) - hook.pull).norm();
  return motion;
}

}  // namespace slung_load
