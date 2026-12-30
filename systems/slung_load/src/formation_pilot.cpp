#include "slung_load/formation_pilot.h"

#include <algorithm>
#include <cmath>

namespace slung_load {

namespace {
constexpr double kStep = FormationMpc::kStep;
constexpr double kInstant = 1e-6;  // s: closer than this is the same time

// Of a measured tension, how much a solve starts from; the rest is what the last one planned. A cable is a stiff spring
// that rings faster than the MPC can follow: with all of it the formation shakes itself apart within a second. The
// aircraft pull with the force that is planned, at their own, much higher rate, and give way along the cable.
constexpr double kTensionTrust = 0.2;
}  // namespace

State FormationPilot::predict(State x, double from, double to, const Outside& outside) const
{
  // counted from the start of the solution: a double of wall-clock size is too coarse to step along
  const double end = to - *start_;
  for (double at = from - *start_; at < end - kInstant;) {
    const int    k = static_cast<int>(std::floor((at + kInstant) / kStep));
    const double until = std::min(end, (k + 1) * kStep);
    const Input  u = k < FormationMpc::kSteps ? flown_.u[std::max(k, 0)] : Input::Zero();
    x = FormationMpc::advance(x, u, until - at, outside);
    at = until;
  }
  return x;
}

std::optional<FormationPilot::Trajectories> FormationPilot::step(
  double now, double stamp, State measured, const Plan& plan, double plan_start, const Outside& outside)
{
  normalize(measured);
  if (!start_ || stamp > *start_ + kAlone) {
    // it begins in the middle of a flight that others have flown so far: along the plan
    mpc_.reset();
    start_ = stamp;
    for (int n = 0; n <= FormationMpc::kSteps; ++n) {
      flown_.x[n] = plan.state(stamp - plan_start + n * kStep);
      if (n < FormationMpc::kSteps) {
        flown_.u[n] = plan.input(stamp - plan_start + n * kStep);
      }
    }
  }
  const double place = std::clamp((stamp - *start_) / kStep, 0.0, FormationMpc::kSteps - 1e-9);
  const int    k = static_cast<int>(place);
  for (int i = 0; i < kUavs; ++i) {
    const int  a = at::cable_acceleration(i);
    const Vec3 s = part(measured, at::cable(i)), r = part(measured, at::cable_rate(i));
    const Vec3 last = (k + 1 - place) * part(flown_.x[k], a) + (place - k) * part(flown_.x[k + 1], a);
    // the model keeps both across the cable
    measured.segment<3>(at::cable_rate(i)) = r - r.dot(s) * s;
    measured.segment<3>(a) = last - last.dot(s) * s;
    const int    t = at::tension(i);
    const double planned = (k + 1 - place) * flown_.x[k][t] + (place - k) * flown_.x[k + 1][t];
    measured[t] = planned + kTensionTrust * (measured[t] - planned);
  }

  const double        due = now + kStep;
  FormationMpc::Knots wanted;
  for (int n = 0; n <= FormationMpc::kSteps; ++n) {
    const double time = due - plan_start + n * kStep;
    wanted.x[n] = plan.state(time);
    if (n < FormationMpc::kSteps) {
      wanted.u[n] = plan.input(time);
    }
  }
  mpc_.shift(static_cast<int>(std::lround((due - guess_) / kStep)));
  solution_ = mpc_.solve(predict(measured, stamp, due, outside), wanted, outside);
  guess_ = due;
  if (!solution_.ok) {
    return std::nullopt;
  }
  flown_ = solution_.knots;
  start_ = due;
  Trajectories result;
  for (HookTrajectory& path : result) {
    path = {due, kStep, {}};
    path.knots.reserve(flown_.x.size());
  }
  for (State x : flown_.x) {
    normalize(x);
    for (int i = 0; i < kUavs; ++i) {
      result[i].knots.push_back(hookOf(vehicle_, x, i, outside));
    }
  }
  return result;
}

}  // namespace slung_load
