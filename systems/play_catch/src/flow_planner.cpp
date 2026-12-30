#include "play_catch/flow_planner.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace play_catch {

namespace {

constexpr double kBeyond = 0.3;       // m beyond the reach that the net still tries, as CatchPlanner does
constexpr double kTooLate = 0.4;      // s after the ball should have come: it has not
constexpr double kHop = 0.25;         // s: a ball that flies so soon after it came has hopped
constexpr double kThrown = 0.06;      // s that it has flown: it is on its way back
constexpr double kStandstill = 0.5;   // s in which it can always come to rest
constexpr double kFastest = 5.0;      // m/s, along each axis
constexpr double kLowest = 0.7;       // m, an aircraft over the ground
constexpr double kFirm = 0.2;         // the part of the way to the acceleration asked for that is gone in one step: aircraft do not follow a jerk
constexpr double kLightest = 1.0, kHardest = 26.0;  // m/s^2 against gravity: an aircraft cannot push down, and has 27 with its share of the net
constexpr double kAbsurd = 40.0;      // m/s^2: a stroke may ask for a little more than they have, but whoever wants so much has jumped
constexpr double kInNet = 1.0;        // m from below the hooks' middle, at most: what lies elsewhere has come down beside the net
constexpr double kHangs = 0.55;       // m, how far below them the ball is
constexpr double kAside = 0.05;       // m from where it waits: it has only been stopped
constexpr double kLongestFlight = 3.0;  // s
constexpr double kPull = 1.3;         // parts of the taut radius: an aircraft that is sent beyond it pulls the net tight, which throws the ball
constexpr double kThrowStarts = 2.0;  // m from the kid, at most: what begins to fly elsewhere is no throw of its
constexpr double kCalm = 0.3;         // s, over which the pulls of the empty net are smoothed
constexpr double kSample = 0.02;      // s
constexpr double kPeak = 1.875;       // of a way from rest to rest: the fastest that it goes, over the mean

/// The most that an action asks for, and the most that it may change from step to step.
Pose most()
{
  return {Vec3(30, 30, 30), Vec2(40, 40), 25};
}
Pose change()
{
  return {Vec3(6, 6, 6), Vec2(10, 10), 6};
}

/// As six numbers, in the order of an action.
using Six = Eigen::Matrix<double, FlowPlanner::kActions, 1>;
Six toSix(const Pose& pose)
{
  return (Six() << pose.middle, pose.lean, pose.radius).finished();
}
Pose toPose(const Six& six)
{
  return {six.head<3>(), six.segment<2>(3), six[5]};
}

/// How the net may be held: @p wider (at least 1) is what is allowed beyond where the network is stopped.
struct Bounds
{
  Six low, high;
  Bounds(const Setup& setup, double taut, double wider)
  {
    low = toSix({setup.wait - wider * Vec3(2.5, 2.5, 0.8), Vec2::Constant(-1.1 * wider), 0.5 * taut / wider});
    high = toSix({setup.wait + wider * Vec3(2.5, 2.5, 2.5), Vec2::Constant(1.1 * wider), kPull * taut * wider});
  }
};
constexpr double kWider = 1.08;

/// Where it comes to rest in kStandstill, as Course::rest has it.
Six stopOf(const Six& place, const Six& velocity, const Six& acceleration)
{
  return place + velocity * (kStandstill / 2) + acceleration * (kStandstill * kStandstill / 12);
}

/// The most that an aircraft has to give for that motion, over its mass, m/s^2.
double hardestOf(const Setup& setup, const Motion& motion)
{
  constexpr double kSmall = 0.002;
  double           most = 0;
  for (int i = 0; i < kAircraft; ++i) {
    const auto place = [&](double t) { return placeOf(setup, motion.pose + motion.velocity * t + motion.acceleration * (t * t / 2), i); };
    most = std::max(most, ((place(kSmall) - 2 * place(0) + place(-kSmall)) / (kSmall * kSmall) + Vec3(0, 0, setup.aircraft.gravity)).norm());
  }
  return most;
}

}  // namespace

FlowTuning FlowTuning::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  const auto positive = [&](const char* key) { return file.view("flow").required<double>(key, hypha::constraints::positive()); };
  return {positive("above"), positive("radius"), positive("brake_s"), positive("brake_least_s"), positive("back_s"),
          positive("sink"), positive("kid_least"), positive("longest_s")};
}

FlowPlanner::FlowPlanner(const Setup& setup, const FlowTuning& tuning, Pilot pilot)
  : setup_(setup), tuning_(tuning), pilot_(std::move(pilot)), taut_(tautRadius(setup)), course_(0.0, {this->waiting(), {}, {}})
{}

FlowPlanner::FlowPlanner(const Setup& setup, const FlowTuning& tuning, Drawer drawer) : FlowPlanner(setup, tuning, Pilot())
{
  drawer_ = std::move(drawer);
}

FlowPlanner::FlowPlanner(const Setup& setup, const FlowTuning& tuning, const Network& network)
  : FlowPlanner(setup, tuning, [network, memory = Network::Memory()](const Known&, const Seen& seen, const FlowPlanner&) mutable {
      const std::vector<float> said = network(seen, memory);
      Action                   action;
      std::ranges::copy(said, action.begin());
      return action;
    })
{
  if (network.sizes().front() != kSeen || network.sizes().back() != kActions) {
    throw std::invalid_argument("the network is not one that flies the net");
  }
}

Pose FlowPlanner::waiting() const
{
  return {setup_.wait + Vec3(0, 0, tuning_.above), Vec2::Zero(), tuning_.radius * taut_};
}

FlowPlanner::Action FlowPlanner::toAction(const Pose& before, const Pose& after)
{
  const Six parts = toSix(before + (after - before) * (1 / kFirm)).cwiseQuotient(toSix(most()));
  Action    action;
  std::ranges::transform(parts, action.begin(), [](double part) { return static_cast<float>(std::clamp(part, -1.0, 1.0)); });
  return action;
}

FlowPlanner::Seen FlowPlanner::see(const Known& known) const
{
  const Motion now = course_.at(known.time);
  Seen         seen{};
  size_t       next = 0;
  const auto   put = [&](double value) { seen[next++] = static_cast<float>(std::clamp(value, -5.0, 5.0)); };
  const auto   vector = [&](const auto& value, double scale) { std::ranges::for_each(value, [&](double one) { put(scale * one); }); };
  const auto   pose = [&](const Pose& value, double place, double lean, double radius) {
    vector(value.middle, place);
    vector(value.lean, lean);
    put(radius * value.radius);
  };
  put(known.ball.flying);
  put(landed_.has_value());
  put(landed_ ? known.time - *landed_ : 0.0);
  put(known.time - meet_->time);
  put(left_ ? 10 * (known.time - *left_) : 0.0);
  pose(now.pose - this->waiting(), 2.0, 2.0, 5.0);
  pose(now.velocity, 0.5, 0.5, 1.0);
  pose(now.acceleration, 0.1, 0.1, 0.2);
  constexpr double kSmall = 1e-3;
  for (int i = 0; i < kAircraft; ++i) {  // what pulls on an aircraft shows in how far it is off
    const Vec3 place = placeOf(setup_, now.pose, i);
    vector(known.aircraft[i].position - place, 5.0);
    vector(known.aircraft[i].velocity - (placeOf(setup_, now.pose + now.velocity * kSmall, i) - place) / kSmall, 1.0);
  }
  vector(known.ball.ball.position - now.pose.middle, 1.0);
  vector(known.ball.ball.velocity, 0.2);
  put(2 * known.ball.deviation);
  vector(meet_->place - now.pose.middle.head<2>(), 2.0);
  vector(comes_, 0.2);
  put(2 * meet_->deviation());
  put(miss_.has_value());
  vector(miss_.value_or(Vec2::Zero()), 2.0);
  return seen;
}

bool FlowPlanner::safe(const Course& course) const
{
  const Bounds bounds(setup_, taut_, kWider);
  for (double t = course.start(); t < course.end() + kSample; t += kSample) {
    const Pose pose = course.at(t).pose;
    const Six  held = toSix(pose);
    if (!((held.array() >= bounds.low.array()).all() && (held.array() <= bounds.high.array()).all())) {
      return false;
    }
    for (int i = 0; i < kAircraft; ++i) {
      const Vec3 place = placeOf(setup_, pose, i);
      if ((place.head<2>() - setup_.kid.at).norm() < tuning_.kid_least || place.z() < kLowest) {
        return false;
      }
    }
  }
  return true;
}

bool FlowPlanner::follow(double time, const Action& action)
{
  constexpr double h = kTick, T = kStandstill;
  const Motion     now = course_.at(time);
  const Six        place = toSix(now.pose), velocity = toSix(now.velocity), before = toSix(now.acceleration), step = toSix(change());
  Six              wanted;
  std::ranges::transform(action, wanted.begin(), [](float part) { return std::isfinite(part) ? std::clamp<double>(part, -1.0, 1.0) : 0.0; });
  wanted = before + (kFirm * (wanted.cwiseProduct(toSix(most())) - before)).cwiseMax(-step).cwiseMin(step);

  // The acceleration goes in a straight line from what it was to what is wanted. No more of it than lets the net come to rest within its
  // bounds, and not more than kFastest soon after.
  const Bounds bounds(setup_, taut_, 1.0);
  const Six    drift = stopOf(place + velocity * h + before * (h * h / 3), velocity + before * (h / 2), Six::Zero());
  const double gain = h * h / 6 + h / 2 * T / 2 + T * T / 12;
  wanted = wanted.cwiseMax((bounds.low - drift) / gain).cwiseMin((bounds.high - drift) / gain);
  constexpr double kSoon = 0.1;
  wanted.head<3>() = wanted.head<3>().cwiseMax((-Vec3::Constant(kFastest) - velocity.head<3>()) / kSoon).cwiseMin((Vec3::Constant(kFastest) - velocity.head<3>()) / kSoon);

  for (const double part : {1.0, 0.5, 0.0}) {  // of the change, if an aircraft cannot fly all of it
    const Six    after = before + part * (wanted - before);
    const Six    after_velocity = velocity + (before + after) * (h / 2), after_place = place + velocity * h + (before / 3 + after / 6) * (h * h);
    const Motion next{toPose(after_place), toPose(after_velocity), toPose(after)};
    Course       course(time, now);
    course.to(next, h).rest(T, toPose(stopOf(after_place, after_velocity, after)));
    if (this->flyable(next) && this->safe(course)) {
      course_ = course;
      return true;
    }
  }
  return false;
}

bool FlowPlanner::flyable(const Course& course) const
{
  for (double t = course.start(); t < course.end(); t += 2 * kSample) {
    if (!this->flyable(course.at(t))) {
      return false;
    }
  }
  return true;
}

bool FlowPlanner::flyable(const Motion& motion) const
{
  constexpr double kSmall = 0.002;
  for (int i = 0; i < kAircraft; ++i) {
    const auto place = [&](double t) { return placeOf(setup_, motion.pose + motion.velocity * t + motion.acceleration * (t * t / 2), i); };
    const Vec3 force = (place(kSmall) - 2 * place(0) + place(-kSmall)) / (kSmall * kSmall) + Vec3(0, 0, setup_.aircraft.gravity);
    if (force.z() < kLightest || force.norm() > kHardest) {
      return false;
    }
  }
  return true;
}

void FlowPlanner::draw(const Known& known)
{
  const auto course = drawer_(known, *this);
  if (!course || !this->safe(*course)) {
    return;
  }
  for (double t = course->start(); t < course->end(); t += 2 * kSample) {
    if (!(hardestOf(setup_, course->at(t)) < kAbsurd)) {
      return;
    }
  }
  course_ = *course;
}

void FlowPlanner::goBack(double time, bool stops)
{
  phase_ = Phase::kWaiting;
  if (stops) {  // it brakes as it was drawn, and then goes back: slowly, as a net that sinks faster than it falls is blown up into the rotors
    const Pose far = this->waiting() - course_.at(course_.end()).pose;
    Course     course = time > course_.end() ? Course(time, course_.at(time)) : course_;
    course.to({this->waiting(), {}, {}}, std::max(tuning_.back, kPeak * std::abs(far.middle.z()) / tuning_.sink));
    if (this->safe(course)) {
      course_ = course;
    }
    return;
  }
  const Motion now = course_.at(time), waiting{this->waiting(), {}, {}};
  constexpr int kTries = 8;
  for (const bool must_fly : {true, false}) {
    for (int k = 0; k < kTries; ++k) {  // the gentlest stop first, but what stops later comes nearer to the kid
      Course course(time, now);
      course.rest(tuning_.brake + (tuning_.brake_least - tuning_.brake) * k / (kTries - 1), waiting.pose).to(waiting, tuning_.back);
      if (this->safe(course) && (!must_fly || this->flyable(course))) {
        course_ = course;
        return;
      }
    }
  }
  // it comes to rest as it already was to, and from there it goes back
  Course course = course_;
  course.to(waiting, tuning_.back);
  if (this->safe(course)) {
    course_ = course;
  }
}

void FlowPlanner::step(const Known& known)
{
  const double                   time = known.time;
  const BallState&               ball = known.ball;
  const std::optional<Crossing>& meet = known.meet;
  if (ball.flights < played_) {  // a tracker that has started again counts anew
    played_ = ball.flights - (ball.flying ? 1 : 0);
  }
  if (phase_ == Phase::kWaiting) {
    for (int i = 0; known.pull && !ball.flying && i < kAircraft; ++i) {
      calm_[i] += kTick / kCalm * ((*known.pull)[i] - calm_[i]);
    }
    if (ball.flying && ball.flights == played_ && ball.ball.velocity.x() > 0) {  // its own throw, and not how the ball hops afterwards
      if (!back_ || ball.ball.position.z() > setup_.kid.chest_height) {  // what flew over the kid and came down far behind it has missed it here
        back_ = ball.ball;
      }
    } else if (back_) {  // it is with the kid, or wherever
      miss_ = missOf(setup_, *back_);
      back_.reset();
    }
    if (time > course_.end() && (course_.at(time).pose.middle - this->waiting().middle).norm() > kAside) {
      this->goBack(time);
    }
    const bool comes = ball.flying && ball.flights > played_ && meet && (ball.ball.position.head<2>() - setup_.kid.at).norm() < kThrowStarts;
    if (!comes || (meet->place - setup_.wait.head<2>()).norm() > setup_.kid.reach + kBeyond + meet->deviation()) {
      return;
    }
    phase_ = Phase::kFlowing;
    landed_.reset();
    left_.reset();
  }

  if (!landed_ && ball.flying && meet) {
    meet_ = meet;
    Flight then = ball.ball;
    then.fly(setup_, std::clamp(meet->time - ball.time, 0.0, kLongestFlight));
    comes_ = then.velocity;
  }
  const bool in_net = (ball.ball.position - course_.at(time).pose.middle + Vec3(0, 0, kHangs)).norm() < kInNet;
  if (!landed_ && !ball.flying && in_net) {
    landed_ = time;
  }
  if (landed_ && ball.flying) {
    left_ = left_.value_or(time);
  } else {
    left_.reset();
  }

  const bool missed = !landed_ && (!ball.flying || time > meet_->time + kTooLate);
  const bool thrown = left_ && time - *left_ > kThrown && *left_ - *landed_ > kHop;
  const bool kept = landed_ && time - *landed_ > tuning_.longest;
  const bool over = missed || thrown || kept;
  if (drawer_ && !over) {
    this->draw(known);
  } else if (over || !this->follow(time, pilot_(known, this->see(known), *this))) {
    played_ = ball.flights;
    this->goBack(time, drawer_ && !missed);
  }
}

}  // namespace play_catch
