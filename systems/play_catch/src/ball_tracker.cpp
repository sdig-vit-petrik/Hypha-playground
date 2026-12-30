#include "play_catch/ball_tracker.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace play_catch {

namespace {

constexpr double kFree = 6.0;      // m/s^2: the air pushes a ball with less, a hand, a net or the ground with more
constexpr int    kSureFree = 5, kSureDown = 2;  // samples in a row. A ball that hops where it lies does not fly
constexpr double kMostPush = 200;  // m/s^2 that can be
constexpr double kMostRange = 50;  // m

constexpr double kAirNoise = 0.5;   // m/s^2: what is not known of the air
constexpr double kRestNoise = 1.0;  // m/s: how a ball moves that lies in something
constexpr double kToldNoise = 0.1;  // m/s: and one of which somebody has said where it lies
constexpr double kFarOff = 1.0;     // m: distances that are so far off mean that the ball has been carried away

// What is known of a kid's throw before it is measured. It throws towards the net, from where it stands.
constexpr double kNearKid = 1.5;                 // m
constexpr double kInHand = 0.6;                  // m above the ground: lower it lies at the kid's feet, and what flies up from there has hopped
constexpr double kHandOff = 0.1, kThrowOff = 0.6;  // m, m/s
constexpr double kLost = 3.0, kAnySpeed = 5.0;   // m, m/s: nothing is known
constexpr double kSwung = 1.5;                   // m

// How hard the air pushes a ball in flight tells how much it slows it.
constexpr double kKnown = 0.4;                  // s after it was let go: then it is known well enough how fast it is
constexpr double kNoWash = 1.2;                 // m from the middle of the waiting net, towards the kid: from there on no rotor blows at it
constexpr double kBelieved = 20.0;              // m^2/s^4: so much the file counts. In a flight some 300 are gathered
constexpr double kDragLeast = 0.4, kDragMost = 2.5;

}  // namespace

double Crossing::deviation() const
{
  return std::sqrt(covariance.selfadjointView<Eigen::Lower>().eigenvalues().maxCoeff());
}

BallTracker::BallTracker(const Setup& setup) : setup_(setup), drag_area_(setup.ball.drag_area), felt_(kBelieved), foreseen_(kBelieved)
{
  estimate_.p.setZero();
  estimate_.p.diagonal().tail<kStations>().setConstant(setup.range_bias * setup.range_bias);
  this->forget(0, this->hand(), Vec3::Constant(kLost));
  this->forget(3, Vec3::Zero(), Vec3::Zero());
}

void BallTracker::forget(int first, const Vec3& value, const Vec3& deviation)
{
  estimate_.x.x.segment<3>(first) = value;
  estimate_.p.middleRows<3>(first).setZero();
  estimate_.p.middleCols<3>(first).setZero();
  estimate_.p.diagonal().segment<3>(first) = deviation.cwiseAbs2();
}

void BallTracker::push(double time, double size)
{
  if (!std::isfinite(time) || !std::isfinite(size) || std::abs(size) > kMostPush || (heard_ && time <= *heard_)) {
    return;
  }
  heard_ = time;
  if (flying_ && size < kFree && time > since_ + kKnown) {
    this->feel(size);
  }
  if ((size < kFree) == flying_) {
    alike_ = 0;
    return;
  }
  if (alike_++ == 0) {
    first_ = time;
  }
  if (alike_ == (flying_ ? kSureDown : kSureFree)) {
    alike_ = 0;
    if (flying_) {
      this->landed(first_);
    } else {
      this->letGo(first_);
    }
  }
}

void BallTracker::feel(double push)
{
  const Flight ball = estimate_.x.flight();
  if (ball.position.x() < setup_.wait.x() + kNoWash) {
    return;
  }
  const double foreseen = 0.5 * setup_.aircraft.air_density * drag_area_ / setup_.ball.mass * ball.velocity.squaredNorm();
  felt_ += push * foreseen;
  foreseen_ += foreseen * foreseen;
  setup_.ball.drag_area = drag_area_ * std::clamp(felt_ / foreseen_, kDragLeast, kDragMost);
}

void BallTracker::letGo(double time)
{
  const Vec3 hand = this->hand();
  const Vec3 from = estimate_.x.flight().position;
  if ((from - hand).norm() < kNearKid && from.z() > kInHand) {
    const double flight = (setup_.kid.flight[0] + setup_.kid.flight[1]) / 2;
    Vec3         velocity = (setup_.wait - hand) / flight + Vec3(0, 0, setup_.aircraft.gravity * flight / 2);
    for (int k = 0; k < 5; ++k) {
      Flight guess{hand, velocity};
      guess.fly(setup_, flight);
      velocity += (setup_.wait - guess.position) / flight;
    }
    this->forget(0, hand, Vec3::Constant(kHandOff));
    this->forget(3, velocity, Vec3::Constant(kThrowOff));
  } else {
    // thrown by the net: while it was swung it went faster than a ball that lies somewhere
    this->forget(0, from, Vec3::Constant(kSwung));
    this->forget(3, Vec3::Zero(), Vec3::Constant(kAnySpeed));
  }
  flying_ = true;
  ++flights_;
  since_ = time;
  time_ = time;
}

void BallTracker::landed(double time)
{
  if (time_ && time > *time_) {
    Flight ball = estimate_.x.flight();
    ball.fly(setup_, time - *time_);
    estimate_.x.x.head<3>() = ball.position;
  }
  flying_ = false;
  since_ = time;
  time_ = time;
  told_ = false;
  this->forget(3, Vec3::Zero(), Vec3::Zero());
}

void BallTracker::ranges(double time, const Ranges& ranges)
{
  using Four = Eigen::Matrix<double, kStations, 1>;
  const Four measured = Eigen::Map<const Four>(ranges.data());
  if (!std::isfinite(time) || !measured.allFinite() || measured.minCoeff() < -1.0 || measured.maxCoeff() > kMostRange ||
      (ranged_ && time <= *ranged_) || time < since_) {
    return;
  }
  ranged_ = time;
  const double                     dt = time_ ? std::max(0.0, time - *time_) : 0.0;
  time_ = time_ ? std::max(*time_, time) : time;
  Estimate::Error noise = Estimate::Error::Zero();
  if (flying_) {
    noise.segment<3>(3).setConstant(kAirNoise * kAirNoise * dt * dt);
  } else {
    const double speed = told_ ? kToldNoise : kRestNoise;
    noise.head<3>().setConstant(speed * speed * dt * 0.02);  // a walk of steps of 20 ms
  }
  estimate_.predict(
    [&](const Estimate& from) {
      Estimate to = from;
      if (flying_ && dt > 0) {
        Flight ball = from.flight();
        ball.fly(setup_, dt);
        to.x.head<3>() = ball.position;
        to.x.segment<3>(3) = ball.velocity;
      }
      return to;
    },
    noise);

  const auto residual = [&](const Estimate& at) {
    Four off;
    for (int s = 0; s < kStations; ++s) {
      off[s] = measured[s] - (at.x.head<3>() - setup_.stations[s]).norm() - at.x[6 + s];
    }
    return off;
  };
  if (!flying_ && residual(estimate_.x).cwiseAbs().maxCoeff() > kFarOff) {
    // most likely the kid has it again
    Estimate there = estimate_.x;
    there.x.head<3>() = this->hand();
    const bool with_kid = residual(there).cwiseAbs().maxCoeff() < kFarOff;
    told_ = false;
    this->forget(0, with_kid ? this->hand() : estimate_.x.flight().position, Vec3::Constant(with_kid ? kNearKid / 3 : kLost));
  }
  const Four deviation = Four::Constant(setup_.range_noise);
  estimate_.correct<kStations>(residual, deviation);
  // The stations stand on the ground, and what is as far below them as above has the same distances.
  if (!flying_ && estimate_.x.x.z() < setup_.ball.radius) {
    const Vec3 place = estimate_.x.flight().position;
    this->forget(0, Vec3(place.x(), place.y(), std::max(setup_.ball.radius, -place.z())), Vec3::Constant(kRestNoise));
  }
}

void BallTracker::lies(const Vec3& where, double deviation)
{
  if (flying_ || told_ || !where.allFinite() || !(deviation > 0)) {
    return;
  }
  told_ = true;
  this->forget(0, where, Vec3::Constant(deviation));
}

BallState BallTracker::state() const
{
  return {flying_, flights_, since_, time_.value_or(0.0), estimate_.x.flight(),
          std::sqrt(estimate_.p.diagonal().head<3>().maxCoeff()), setup_.ball.drag_area / drag_area_};
}

std::optional<Crossing> BallTracker::crossing(double height) const
{
  if (!flying_) {
    return std::nullopt;
  }
  const auto here = fall(setup_, estimate_.x.flight(), height);
  if (!here) {
    return std::nullopt;
  }
  Eigen::Matrix<double, 2, 6> slope;
  for (int k = 0; k < 6; ++k) {
    constexpr double kSmall = 1e-3;
    const auto       more = fall(setup_, estimate_.x.moved(kSmall * Estimate::Error::Unit(k)).flight(), height);
    if (!more) {
      return std::nullopt;
    }
    slope.col(k) = (*more - *here).head<2>() / kSmall;
  }
  return Crossing{*time_ + here->z(), here->head<2>(), slope * estimate_.p.topLeftCorner<6, 6>() * slope.transpose()};
}

}  // namespace play_catch
