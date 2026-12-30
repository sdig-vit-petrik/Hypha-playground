#include "play_catch/course.h"

#include <algorithm>
#include <cmath>

namespace play_catch {

Course& Course::to(const Motion& to, double length)
{
  legs_.push_back({this->end(), this->end() + length, this->last(), to});
  return *this;
}

Course& Course::reach(const Pose& there, double length)
{
  // the jerk that is least with a free end falls to zero there, as a parabola
  const Motion& a = this->last();
  const double  t = length;
  const Pose    short_of = there - (a.pose + a.velocity * t + a.acceleration * (t * t / 2));
  return this->to({there, a.velocity + a.acceleration * t + short_of * (2.5 / t), a.acceleration + short_of * (10.0 / (3.0 * t * t))}, t);
}

Course& Course::pass(const Pose& there, const Pose& velocity, double length)
{
  // the jerk that is least with a free acceleration at the end is zero there
  const Motion& a = this->last();
  const double  t = length;
  const Pose    acceleration = ((there - a.pose) * -60 + a.velocity * (24 * t) + velocity * (36 * t) + a.acceleration * (3 * t * t)) * (1 / (9 * t * t));
  return this->to({there, velocity, acceleration}, t);
}

double Course::hardest() const
{
  double most = 0;
  for (double t = start_; t < this->end(); t += 0.02) {
    most = std::max(most, this->at(t).acceleration.middle.norm());
  }
  return most;
}

Course& Course::carry(const Vec3& velocity, double length)
{
  const Motion& a = this->last();
  Motion        there{a.pose, {}, {}};
  there.pose.middle += (a.velocity.middle + velocity) * (length / 2) + a.acceleration.middle * (length * length / 12);
  there.velocity.middle = velocity;
  return this->to(there, length);
}

Course& Course::rest(double length, const Pose& held, double up_length)
{
  if (up_length < length) {  // what is left of the other coordinates' way is the same way still
    Course      level(this->end(), this->last());
    const auto  end = level.rest(length, held).last();
    Motion      then = level.at(level.start() + up_length);
    const auto& a = this->last();
    const auto  z = [](const Pose& pose) { return pose.middle.z(); };
    then.pose.middle.z() = z(a.pose) + z(a.velocity) * up_length / 2 + z(a.acceleration) * up_length * up_length / 12;
    then.velocity.middle.z() = then.acceleration.middle.z() = 0;
    Motion there = end;
    there.pose.middle.z() = then.pose.middle.z();
    return this->to(then, up_length).to(there, length - up_length);
  }
  const Motion& a = this->last();
  Pose          there = held;
  there.middle = a.pose.middle + a.velocity.middle * (length / 2) + a.acceleration.middle * (length * length / 12);
  return this->to({there, {}, {}}, length);
}

Motion Course::at(double time) const
{
  if (legs_.empty()) {
    return {from_.pose, {}, {}};
  }
  if (time <= start_) {  // as it must have come there
    const double t = time - start_;
    return {from_.pose + from_.velocity * t + from_.acceleration * (t * t / 2), from_.velocity + from_.acceleration * t, from_.acceleration};
  }
  if (time >= this->end()) {
    return {legs_.back().to.pose, {}, {}};
  }
  const Leg&   leg = *std::ranges::find_if(legs_, [&](const Leg& each) { return time < each.end; });
  const double h = leg.end - leg.begin, s = (time - leg.begin) / h;
  const Pose   v0 = leg.from.velocity * h, v1 = leg.to.velocity * h, a0 = leg.from.acceleration * (h * h),
             a1 = leg.to.acceleration * (h * h), d = leg.to.pose - leg.from.pose;
  const Pose c3 = d * 10 - v0 * 6 - v1 * 4 - a0 * 1.5 + a1 * 0.5, c4 = d * -15 + v0 * 8 + v1 * 7 + a0 * 1.5 - a1,
             c5 = d * 6 - v0 * 3 - v1 * 3 - a0 * 0.5 + a1 * 0.5;
  return {leg.from.pose + (v0 + (a0 * 0.5 + (c3 + (c4 + c5 * s) * s) * s) * s) * s,
          (v0 + (a0 + (c3 * 3 + (c4 * 4 + c5 * (5 * s)) * s) * s) * s) * (1 / h),
          (a0 + (c3 * 6 + (c4 * 12 + c5 * (20 * s)) * s) * s) * (1 / (h * h))};
}

Path pathOf(const Setup& setup, const Course& course, int i, double from, double length, double too_high)
{
  constexpr double kStep = 0.02, kSmall = 0.002;
  // from a little before: who follows it takes slopes on both sides of now
  Path path{from - kStep, kStep, {}};
  for (int k = 0; (k - 1) * kStep <= length + 1e-9; ++k) {
    const Motion now = course.at(path.start + k * kStep);
    const auto   place = [&](double t) { return placeOf(setup, now.pose + now.velocity * t + now.acceleration * (t * t / 2), i); };
    const Vec3   here = place(0), before = place(-kSmall), after = place(kSmall);
    path.knots.push_back({here + Vec3(0, 0, too_high), (after - before) / (2 * kSmall), (after - 2 * here + before) / (kSmall * kSmall), Vec3::Zero()});
  }
  return path;
}

}  // namespace play_catch
