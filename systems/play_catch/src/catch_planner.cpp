#include "play_catch/catch_planner.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>

namespace play_catch {

namespace {

constexpr double kTooLate = 0.4;     // s after it should have come: it has not
constexpr double kBeyond = 0.3;      // m beyond the reach that the net still tries: where the ball comes down is known no better
constexpr double kThrown = 0.4;      // s after the swing the ball has left the net
constexpr double kInNet = 0.6;       // m around where it should lie
constexpr double kFasterMost = 0.15, kLeftMost = 0.25;

std::array<double, 2> two(const hypha::ConfigView& table, const char* key)
{
  return table.required<std::array<double, 2>>(key);
}

}  // namespace

Tuning Tuning::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  const auto positive = [&](const char* table, const char* key) {
    return file.view(table).required<double>(key, hypha::constraints::positive());
  };
  const auto any = [&](const char* table, const char* key) { return file.view(table).required<double>(key); };
  const auto hooks = file.view("hold").required<std::array<double, 3>>("hooks");
  const auto velocity = two(file.view("throw"), "velocity"), acceleration = two(file.view("throw"), "acceleration");
  return {{positive("catch", "radius"), positive("catch", "close"), positive("catch", "above"), any("catch", "behind"), any("catch", "lean"),
           any("catch", "along"), any("catch", "carry"), positive("catch", "carry_s"), positive("catch", "brake_s"), positive("catch", "last_s"), positive("catch", "acceleration_most")},
          {positive("hold", "radius"), Vec3(hooks[0], hooks[1], hooks[2]), positive("hold", "move_s"), positive("hold", "settle_s"),
           positive("hold", "sag")},
          {positive("throw", "length_s"), any("throw", "forward"), Vec2(velocity[0], velocity[1]), Vec2(acceleration[0], acceleration[1]),
           any("throw", "lean"), any("throw", "lean_rate"), positive("throw", "radius"), any("throw", "radius_rate"),
           positive("throw", "brake_s"), any("throw", "lean_back"), positive("throw", "back_s"), any("throw", "learn")}};
}

const char* nameOf(Phase phase)
{
  switch (phase) {
    case Phase::kWaiting: return "waiting";
    case Phase::kCatching: return "catching";
    case Phase::kHolding: return "holding";
    case Phase::kThrowing: return "throwing";
  }
  return "";
}

CatchPlanner::CatchPlanner(const Setup& setup, const Tuning& tuning)
  : setup_(setup), tuning_(tuning), taut_(tautRadius(setup)), course_(0.0, {this->waiting(), {}, {}})
{}

Pose CatchPlanner::waiting() const
{
  return {setup_.wait + Vec3(0, 0, tuning_.catching.above), Vec2::Zero(), tuning_.catching.radius * taut_};
}

Pose CatchPlanner::holding() const
{
  return {tuning_.hold.hooks, Vec2::Zero(), tuning_.hold.radius * taut_};
}

Course CatchPlanner::swing(double start, const Aim& aim) const
{
  const auto&  t = tuning_.throwing;
  const double left = std::atan2(setup_.kid.at.y() - tuning_.hold.hooks.y(), setup_.kid.at.x() - tuning_.hold.hooks.x()) + aim.left;
  const Vec2   ahead(std::cos(left), std::sin(left));
  const auto   along = [&](const Vec2& forward_and_up) { return Vec3(forward_and_up.x() * ahead.x(), forward_and_up.x() * ahead.y(), forward_and_up.y()); };
  const double faster = 1.0 + aim.faster;

  Pose there = this->holding();
  there.middle += along(t.forward * Vec2(1.0, t.velocity.y() / t.velocity.x()));
  there.lean = t.lean * ahead;
  there.radius = t.radius * taut_;
  Course course(start, {this->holding(), {}, {}});
  course.to({there, {along(faster * t.velocity), t.lean_rate * ahead, t.radius_rate}, {along(faster * t.acceleration), Vec2::Zero(), 0}}, t.length);
  Pose stop = there;
  stop.middle += along(t.velocity) * t.brake / 2;  // a stronger throw stops no nearer to the kid
  stop.lean = -t.lean_back * ahead;  // the aircraft in front lean back: level, the net would draw their strings up to the rotors
  stop.radius = tuning_.catching.radius * taut_;
  course.to({stop, {}, {}}, t.brake).to({this->waiting(), {}, {}}, t.back);
  return course;
}

void CatchPlanner::chase(double time, const Crossing& meet, const Vec3& ball_velocity)
{
  const auto&  how = tuning_.catching;
  const double left = meet.time - time;
  if (left < how.last) {
    return;  // too late to be of any use: the aircraft would only be thrown off their course
  }
  const Vec2 along = ball_velocity.head<2>();
  const Vec2 ahead = along / std::max(along.norm(), 1.0);
  Pose       there = this->waiting();
  there.middle.head<2>() = meet.place + how.behind * ahead;
  there.lean = -how.lean * ahead;
  const Vec3 carry(how.carry * along.x(), how.carry * along.y(), 0);
  Pose       closed;
  closed.radius = how.close * taut_;
  // With the ball as far as the strings allow, else at least under it in time, else as near as it gets.
  const Motion now = course_.at(time);
  for (const double part : {1.0, 0.75, 0.5, 0.25, 0.0}) {
    Pose velocity;
    velocity.middle.head<2>() = part * how.along * along;
    Course course(time, now);
    if (course.pass(there, velocity, left).carry(carry, how.carry_time).rest(how.brake, closed).hardest() < how.acceleration_most) {
      course_ = course;
      return;
    }
  }
  const Pose   drift = now.pose + now.velocity * left + now.acceleration * (left * left / 2);
  const double hard = (there - drift).middle.norm() * 10.0 / (3.0 * left * left);
  there.middle = drift.middle + std::min(1.0, how.acceleration_most / std::max(hard, 1e-9)) * (there - drift).middle;
  course_ = Course(time, now).reach(there, left).carry(carry, how.carry_time).rest(how.brake, closed);
}

void CatchPlanner::hold()
{
  phase_ = Phase::kHolding;
  swing_at_ = 0;
}

void CatchPlanner::goBack(double time)
{
  phase_ = Phase::kWaiting;
  lies_.reset();
  const Motion now = course_.at(time);
  const double far = (now.pose.middle - this->waiting().middle).norm() + now.velocity.middle.norm() / 2;
  course_ = Course(time, now).to({this->waiting(), {}, {}}, std::max(0.8, far));
}

void CatchPlanner::learn(const Flight& ball)
{
  // where it passed the kid, a little later or earlier than it was last seen, by its height above the ground
  Flight       there = ball;
  const double speed = there.velocity.x();
  if (!(speed > 1.0)) {
    return;
  }
  there.fly(setup_, std::clamp((setup_.kid.at.x() - there.position.x()) / speed, -0.3, 0.5));
  const Vec3   off = there.position - setup_.kid.chest();
  const double far = (setup_.kid.at - tuning_.hold.hooks.head<2>()).norm();
  // too high there is too far: as much as it is above, it would come down farther
  const double too_far = off.z() * std::abs(there.velocity.x()) / std::max(1.0, -there.velocity.z());
  if (std::abs(too_far) > 2.0 || std::abs(off.y()) > 2.0) {
    return;  // that was no aim
  }
  aim_.faster = std::clamp(aim_.faster - tuning_.throwing.learn * too_far / (2 * far), -kFasterMost, kFasterMost);
  aim_.left = std::clamp(aim_.left - tuning_.throwing.learn * off.y() / far, -kLeftMost, kLeftMost);
}

void CatchPlanner::step(double time, const BallState& ball, const std::optional<Crossing>& meet, const Vec3& hooks)
{
  if (ball.flights < played_) {  // a tracker that has started again counts anew
    played_ = ball.flights - (ball.flying ? 1 : 0);
    own_.reset();
    back_.reset();
  }
  if (own_ && ball.flying && ball.flights == *own_) {
    back_ = ball.ball;
  } else if (own_ && ball.flights >= *own_) {  // it is with the kid, or wherever
    if (back_) {
      this->learn(*back_);
    }
    back_.reset();
    own_.reset();
  }

  const bool in_net = !ball.flying && (ball.ball.position - hooks + Vec3(0, 0, tuning_.hold.sag)).norm() < kInNet;
  switch (phase_) {
    case Phase::kWaiting:
      if (ball.flying && ball.flights > played_ && meet) {
        const double far = (meet->place - setup_.wait.head<2>()).norm();
        if (far < setup_.kid.reach + kBeyond + meet->deviation()) {
          phase_ = Phase::kCatching;
          this->chase(time, *meet, ball.ball.velocity);
        }
      } else if (in_net && time > course_.end()) {  // it has not left the net
        this->hold();
      }
      break;
    case Phase::kCatching: {
      if (!ball.flying) {
        played_ = ball.flights;
        if (in_net) {
          this->hold();
        } else {
          this->goBack(time);
        }
      } else if (meet) {
        const double far = (meet->place - setup_.wait.head<2>()).norm();
        if (far > setup_.kid.reach + kBeyond + 2 * meet->deviation()) {
          played_ = ball.flights;
          this->goBack(time);
        } else {
          this->chase(time, *meet, ball.ball.velocity);
        }
      } else if (time > course_.end() + kTooLate) {
        played_ = ball.flights;
        this->goBack(time);
      }
      break;
    }
    case Phase::kHolding: {
      const auto& hold = tuning_.hold;
      played_ = ball.flights;  // if it flies it hops, or it has fallen out
      if (swing_at_ == 0) {
        if (time < course_.end()) {
          break;  // it still brakes the ball
        }
        course_ = Course(time, course_.at(time)).to({this->holding(), {}, {}}, hold.move);
        swing_at_ = time + hold.move + hold.settle;
      }
      if (time > swing_at_ - hold.settle / 2) {
        if (!in_net) {
          this->goBack(time);
        } else {
          lies_ = hooks - Vec3(0, 0, hold.sag);
        }
      }
      if (phase_ == Phase::kHolding && time >= swing_at_) {
        phase_ = Phase::kThrowing;
        lies_.reset();
        course_ = this->swing(time, aim_);
      }
      break;
    }
    case Phase::kThrowing: {
      played_ = ball.flights;
      const double stands = course_.end() - tuning_.throwing.back;
      // where the swing dips the ball may hop: its own throw is the flight that is on a little after the swing
      if (!own_ && ball.flying && time > stands - tuning_.throwing.brake + kThrown) {
        own_ = ball.flights;
        back_ = ball.ball;
      }
      if (time > stands) {
        phase_ = Phase::kWaiting;
      }
      break;
    }
  }
}

}  // namespace play_catch
