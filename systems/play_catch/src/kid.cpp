#include "play_catch/kid.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace play_catch {

namespace {

constexpr double kCaught = 0.3;       // s that a caught ball lies in the net
constexpr double kLow = 0.3;          // m: a net that is lower lies on the ground itself
constexpr double kAirborne = 0.05;    // s without the net: it has left it
constexpr double kLost = 1.0;         // s on the ground, until the kid is given it back
constexpr double kPatience = 12.0;    // s after which it is given back wherever it is
constexpr double kFarLeast = 1.6, kFarMost = 2.2;  // m from the middle of the net: a throw out of reach

}  // namespace

Kid::Kid(const Setup& setup, unsigned seed) : setup_(setup), random_(seed + 2000000)
{
  this->rest(0.0);
}

void Kid::rest(double now)
{
  state_ = State::kHolding;
  since_ = now;
  until_ = now + random_.uniform(setup_.kid.wait[0], setup_.kid.wait[1]);
}

Kid::Throw Kid::draw(bool within_reach)
{
  const auto& kid = setup_.kid;
  const auto  off = [&] { return random_.uniform(-kid.hand_off, kid.hand_off); };
  const double x = off(), y = off(), z = off();
  Throw        result;
  result.release.position = Vec3(kid.at.x() + x, kid.at.y() + y, kid.hand_height + z);
  const double least = within_reach ? 0.0 : kFarLeast, most = within_reach ? kid.reach : kFarMost;
  const double far = std::sqrt(random_.uniform(least * least, most * most));  // evenly over the area
  const double turn = random_.uniform(0, 2 * std::numbers::pi);
  result.aim = setup_.wait + far * Vec3(std::cos(turn), std::sin(turn), 0);
  result.flight = random_.uniform(kid.flight[0], kid.flight[1]);

  Vec3 velocity = (result.aim - result.release.position) / result.flight + Vec3(0, 0, setup_.aircraft.gravity * result.flight / 2);
  for (int k = 0; k < 20; ++k) {  // the air takes something off: aim that much farther
    Flight flight{result.release.position, velocity};
    flight.fly(setup_, result.flight);
    velocity += (result.aim - flight.position) / result.flight;
  }
  result.release.velocity = velocity;
  return result;
}

void Kid::throwNow(bool within_reach)
{
  asked_ = within_reach;
}

void Kid::act(Plant& plant)
{
  const double now = plant.time();
  if (state_ == State::kHolding) {
    const bool begin = now >= since_ + setup_.kid.wait[0] && (asked_ || (alone_ && now >= until_));
    if (begin) {
      const bool within = asked_.value_or(true);
      throw_ = this->draw(within);
      score_ = {.within_reach = within, .aim = throw_.aim};
      asked_.reset();
      state_ = State::kSwinging;
      since_ = now;
    } else {
      plant.hold({Vec3(setup_.kid.at.x(), setup_.kid.at.y(), setup_.kid.hand_height), Vec3::Zero()}, Vec3::Zero());
    }
  }
  if (state_ == State::kSwinging) {
    const double left = setup_.kid.swing - (now - since_);
    const Vec3   acceleration = throw_.release.velocity / setup_.kid.swing;
    if (left > 1e-9) {
      const Vec3 velocity = throw_.release.velocity - left * acceleration;
      plant.hold({throw_.release.position - left * (velocity + throw_.release.velocity) / 2, velocity}, acceleration);
    } else {
      plant.hold(throw_.release, acceleration);  // the last step with it
      state_ = State::kPlaying;
      since_ = now;
      score_.time = now;
      lain_ = 0;
      left_ = false;
      lost_.reset();
    }
  } else if (state_ == State::kPlaying) {
    plant.release();
  }
}

void Kid::judge(const Plant& plant)
{
  if (state_ != State::kPlaying) {
    return;
  }
  const double now = plant.time();
  const Touch  touch = plant.touching();
  score_.crash |= touch.aircraft;
  for (int i = 0; i < kAircraft; ++i) {
    const Vec3 here = plant.aircraft(i).position;
    score_.nearest_kid = std::min(score_.nearest_kid, (here.head<2>() - setup_.kid.at).norm());
    for (int j = 0; j < i; ++j) {
      score_.nearest_other = std::min(score_.nearest_other, (here - plant.aircraft(j).position).norm());
    }
  }

  // in the net, left it, back
  const Flight ball = plant.ball();
  if (touch.ball_net) {
    lain_ = std::max(lain_, 0.0) + Plant::kStep;
    since_ = now;
    left_ = false;
  }
  score_.caught |= lain_ > kCaught && ball.position.z() > kLow;
  left_ |= score_.caught && now - since_ > kAirborne;
  bool over = false;
  if (left_ && !lost_) {
    const double miss = (ball.position - setup_.kid.chest()).norm();
    if (miss < score_.miss) {
      score_.miss = miss;
      score_.speed = ball.velocity.norm();
    } else if (score_.miss < setup_.kid.arms) {
      score_.returned = score_.speed <= setup_.kid.speed_most;
      over = true;  // it has it
    }
  }
  if (touch.ball_ground && !lost_) {
    lost_ = now;
  }
  over |= (lost_ && now - *lost_ > kLost) || now - score_.time > kPatience;
  if (over) {
    scores_.push_back(score_);
    this->rest(now);
  }
}

}  // namespace play_catch
