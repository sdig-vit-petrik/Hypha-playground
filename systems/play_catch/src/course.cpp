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

Course& Course::rest(double length)
{
  const Motion& a = this->last();
  return this->to({a.pose + a.velocity * (length / 2) + a.acceleration * (length * length / 12), {}, {}}, length);
}

Motion Course::at(double time) const
{
  if (legs_.empty() || time <= start_) {
    return time <= start_ && !legs_.empty() ? from_ : Motion{from_.pose, {}, {}};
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

Path pathOf(const Setup& setup, const Course& course, int i, double from, double length)
{
  constexpr double kStep = 0.02, kSmall = 0.002;
  Path             path{from, kStep, {}};
  for (int k = 0; k * kStep <= length + 1e-9; ++k) {
    const Motion now = course.at(from + k * kStep);
    const auto   place = [&](double t) { return placeOf(setup, now.pose + now.velocity * t + now.acceleration * (t * t / 2), i); };
    const Vec3   here = place(0), before = place(-kSmall), after = place(kSmall);
    path.knots.push_back({here, (after - before) / (2 * kSmall), (after - 2 * here + before) / (kSmall * kSmall), Vec3::Zero()});
  }
  return path;
}

}  // namespace play_catch
