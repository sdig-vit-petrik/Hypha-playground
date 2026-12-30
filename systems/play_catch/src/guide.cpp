#include "play_catch/guide.h"

#include <hypha/hypha.h>

#include <Eigen/LU>

#include <algorithm>
#include <cmath>

namespace play_catch {

namespace {

constexpr double kLast = 0.3;     // s before the ball comes: from then on the place stays. It is hardly known better later, and to go there takes the harder a tilt
constexpr double kLate = 0.1;     // s before the net has thrown: too late to aim
const Vec2       kPushLeast(-0.6, -0.6), kPushMost(0.9, 0.6);  // m/s, towards the kid and to the left. To the side the net does not throw as far when it goes faster
constexpr std::array kChance{0.25, 0.18};  // m, along and across: so far a throw goes astray by chance
constexpr double kAstrayMost = 0.8;  // m: what went farther along teaches no more than that, and what went farther across was no throw

}  // namespace

Guide::Seen Guide::see(const Setup& setup, const FlowPlanner::Known& known, const FlowPlanner& planner, const Crossing& met, const Vec2& push)
{
  Seen         seen = Seen::Zero();
  int          next = 0;
  const Vec2   ahead = (setup.kid.at - met.place).normalized(), left(-ahead.y(), ahead.x());
  const auto   put = [&](double value) { seen[next++] = value; };
  const auto   level = [&](const Vec2& value) { put(value.dot(ahead)), put(value.dot(left)); };
  const auto   vector = [&](const Vec3& value) { level(value.head<2>()), put(value.z()); };
  const Motion now = planner.course().at(known.time);
  level(push);
  vector(known.ball.ball.position - Vec3(met.place.x(), met.place.y(), setup.wait.z()));
  vector(known.ball.ball.velocity);
  put(known.ball.flying);
  put(known.ball.drag - 1);
  put(planner.landed().value_or(known.time) - met.time);
  vector(planner.comes());
  level(setup.wait.head<2>() - met.place);
  constexpr double kSmall = 1e-3;
  for (int i = 0; i < kAircraft; ++i) {  // what pulls on an aircraft shows in how far it is off
    const Vec3 place = placeOf(setup, now.pose, i);
    vector(known.aircraft[i].position - place);
    vector(known.aircraft[i].velocity - (placeOf(setup, now.pose + now.velocity * kSmall, i) - place) / kSmall);
  }
  const std::array<Vec3, kAircraft> pull = known.pull.value_or(planner.calm());
  for (int i = 0; i < kAircraft; ++i) {  // where the ball is in the net shows in how the strings pull
    vector(pull[i]);
  }
  for (int i = 0; i < kAircraft; ++i) {
    vector(planner.calm()[i]);
  }
  const std::array far{seen[2], seen[3], seen[4], seen[11], seen[12], seen[13], seen[14], seen[15]};  // the ball, how it came, and from where it is thrown
  for (size_t a = 0; a < far.size(); ++a) {
    for (size_t b = a; b < far.size(); ++b) {
      put(far[a] * far[b]);
    }
  }
  return seen;
}

std::vector<Guide::Step> Guide::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  std::vector<Step>       steps;
  for (const hypha::ConfigView step : file.view("aim").list("steps")) {
    const auto offset = step.required<std::array<double, 2>>("offset");
    const auto push = step.required<std::array<double, 4>>("push");
    Step       one{step.required<double>("at"), {offset[0], offset[1]}, {}, {}};
    one.push << push[0], push[1], push[2], push[3];
    one.weights.row(0) = Eigen::Map<const Seen>(step.required<std::array<double, kSeen>>("too_far").data());
    one.weights.row(1) = Eigen::Map<const Seen>(step.required<std::array<double, kSeen>>("too_left").data());
    steps.push_back(one);
  }
  return steps;
}

void Guide::begin(const FlowPlanner& planner, const Crossing& met)
{
  next_ = 0;
  if (!planner.miss() || planner.miss() == learnt_) {
    return;
  }
  learnt_ = planner.miss();
  const Vec2   ahead = (setup_.kid.at - met.place).normalized(), left(-ahead.y(), ahead.x());
  const Vec2   astray(learnt_->dot(ahead), learnt_->dot(left));
  if (std::abs(astray.y()) > kAstrayMost) {
    return;
  }
  for (int k = 0; k < 2; ++k) {
    const double share = unsure_[k] / (unsure_[k] + kChance[k] * kChance[k]);
    habit_[k] += share * std::clamp(astray[k], -kAstrayMost, kAstrayMost);  // it was aimed as if the habit had been known
    unsure_[k] *= 1 - share;
  }
}

Vec2 Guide::operator()(double since, const FlowPlanner::Known& known, const FlowPlanner& planner, const Crossing& met, const Vec2& push)
{
  Vec2 now = push;
  for (; known.pull && next_ < steps_.size() && since >= steps_[next_].at; ++next_) {
    const Step& step = steps_[next_];
    now -= step.push * (step.offset + step.weights * see(setup_, known, planner, met, now) + habit_);
  }
  return now.cwiseMax(kPushLeast).cwiseMin(kPushMost);
}

Crossing Thrower::likely(const Crossing& seen) const
{
  const double          spread = setup_.kid.reach * setup_.kid.reach / 4;  // of what is as likely anywhere in a circle
  const Vec2            middle = setup_.wait.head<2>();
  const Eigen::Matrix2d kept = spread * (seen.covariance + spread * Eigen::Matrix2d::Identity()).inverse();
  return {seen.time, middle + kept * (seen.place - middle), kept * seen.covariance};
}

std::optional<Course> Thrower::operator()(const FlowPlanner::Known& known, const FlowPlanner& planner)
{
  const Motion now = planner.course().at(known.time);
  const auto   withinLimits = [&](const auto& draw) {  // what brakes gently comes nearer to the kid: as gently as there is room for
    for (const double brake : {1.0, 0.85, 0.7}) {
      if (Course course = draw(brake); planner.safe(course)) {
        return course;
      }
    }
    return draw(0.55);
  };
  if (!planner.landed()) {
    const Crossing meet = this->likely(*planner.meet());
    if (meet.time - known.time < kLast || (met_ && met_->time == meet.time)) {
      return std::nullopt;
    }
    const auto along = stroke_.along(known.time, now, meet.time, meet.place);
    if (!along && met_ && met_->time > known.time) {
      return std::nullopt;  // where the ball was to come down has jumped, too late to get there: rather there than nowhere
    }
    met_ = meet;
    push_ = {.along = along.value_or(1.0)};
    if (guide_) {
      guide_->begin(planner, *met_);
    }
    return withinLimits([&](double brake) { return stroke_.from(known.time, now, met_->time, met_->place, push_, brake); });
  }
  const double since = known.time - met_->time;
  if (since > stroke_.throws() - kLate) {
    return std::nullopt;
  }
  const Vec2 push = pusher_ ? pusher_(since, known, planner, *met_, push_.velocity) : guide_ ? (*guide_)(since, known, planner, *met_, push_.velocity) : push_.velocity;
  if (push == push_.velocity) {
    return std::nullopt;
  }
  push_.place += Stroke::kSooner * (stroke_.throws() - since) * (push - push_.velocity);
  push_.velocity = push;
  return withinLimits([&](double brake) { return stroke_.from(known.time, now, met_->time, met_->place, push_, brake); });
}

}  // namespace play_catch
