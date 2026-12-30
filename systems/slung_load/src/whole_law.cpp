#include "slung_load/whole_law.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace slung_load::whole {

std::optional<Left> Loss::look(const Vehicle& vehicle, double dt, const std::array<Itself, 4>& heard, const Thrusts& last, const std::array<double, 4>& stretch,
                         const std::array<double, 4>& tension)
{
  for (int i = 0; i < 4; ++i) {
    double wanted = 0, given = 0;
    for (int r = 0; r < 4; ++r) {  // up slower than any rotor, and down at once: a healthy one gives at least this
      wanted_[i][r] = std::min(last[i][r], wanted_[i][r] + dt / kSlow * (last[i][r] - wanted_[i][r]));
      wanted += wanted_[i][r], given += vehicle.thrustOf(heard[i].rotor_speeds[r]);
    }
    still_[i] = given < 0.3 * wanted ? still_[i] + dt : 0.0;
    // A cable breaks when it pulls. One that has been slack for a while is another matter: by then nobody knows to a centimetre how far its ends are apart
    pulled_[i] = tension[i] > 2.0 ? 0.0 : pulled_[i] + dt;
    loose_[i] = tension[i] < 1.0 && stretch[i] > (pulled_[i] < kSoon ? kStretched : kFar) ? loose_[i] + dt : 0.0;
    if (still_[i] > 0.015) {
      return Left{i, true};
    }
    if (loose_[i] > 0.05) {
      return Left{i, false};
    }
  }
  return std::nullopt;
}

void WholeLaw::fly(std::shared_ptr<const Designs> designs, double start, double over)
{
  const std::optional<Knot> before = design_ != nullptr && over > 0 ? std::optional(this->onTheWay(last_)) : std::nullopt;
  designs_ = std::move(designs), start_ = start;
  design_ = this->designFor(left_);
  if (before) {
    over_ = over, over_from_ = last_;
    jump_ = errorOf(before->x, design_->at(last_ - start_).x);
  } else {
    over_from_ = kNever;
  }
}

Thrusts WholeLaw::step(const Seen& seen, bool watch)
{
  const double now = seen.time, past = now - last_;
  const double dt = past > 1.5 * kPeriod && past < 1.0 ? std::min(past, 10 * kPeriod) : kPeriod;
  last_ = now;
  Guess guess = this->look(seen);
  if (watch && !left_ && designs_->cut[0]) {
    this->watch(seen, guess, dt);
  }
  this->ahead(guess, seen.known, now);
  guess_ = guess;

  // what the model does not explain, in newtons, says how far it is to be trusted
  double strange = (guess.d.force - design_->base(last_ - start_).force).norm();
  for (const Vec3& shove : guess.d.shove) {
    strange = std::max(strange, shove.norm());
  }
  strange = std::clamp((strange - kStrangeFrom) / (kStrangeTo - kStrangeFrom), 0.0, 1.0);
  gentle_ += dt / (strange > gentle_ ? 0.02 : 1.0) * (strange - gentle_);  // at once, and back in its own time
  this->giveWay(guess.x.load, now);
  Knot want = this->wantedAt(now);
  if (left_) {
    this->keepApart(guess.x, want.x);
  } else {
    this->notTouch(guess.x, want.x, design_->at(now - start_ + kSoon).x);
  }
  const Gain     gain = design_->gainAt(now - start_, gentle_);
  const Error    shared = this->within(errorOf(guess.x, want.x));
  const Commands u = want.u - gain.x.cast<double>() * shared - gain.d.cast<double>() * this->known(guess.d, want.x);
  Thrusts        result;
  const double   blind = std::clamp((now - seen.known - 0.1) / 0.3, 0.0, 1.0);  // nobody has known for so long where the load is
  for (int i = 0; i < 4; ++i) {
    // in the place of what others think of this aircraft, what it knows itself
    World mine = guess.x;
    if (seen.own) {
      const Itself& own = (*seen.own)[i];  // the filter knows better how it lies; how it has turned since then it knows itself
      mine.uav[i].q = (seen.learnt.uavs[i].attitude * (seen.heard[i].attitude.conjugate() * own.attitude)).normalized(), mine.uav[i].w = own.rate;
      mine.push[i] = this->pushOf(i, own);
    }
    const int   a = uavAt(i);
    const Error fresh = this->within(errorOf(mine, want.x));
    Vec3        own = u.segment<3>(3 * i) - gain.x.block<3, kUav>(3 * i, a).cast<double>() * (fresh - shared).segment<kUav>(a);
    this->upright(i, own, want, gain, fresh);
    if (const double alone = std::max(blind, this->slack(i, guess.x, guess.d, now)); alone > 0) {
      own += alone * (this->single(i, mine, want, guess.d) - own);
    }
    result[i] = this->rotors(i, mine.uav[i], own, want.x.uav[i]);
  }
  return told_ = result;
}

Pushing WholeLaw::pushOf(int i, const Itself& itself) const
{
  Rotors given;
  for (int r = 0; r < 4; ++r) {
    given[r] = strength_[i] * vehicle_.thrustOf(itself.rotor_speeds[r]);
  }
  const Eigen::Vector4d all = wrench(vehicle_, given);
  return {all[0], all.tail<3>()};
}

const Reference* WholeLaw::designFor(const std::optional<Left>& left) const
{
  if (!left || !designs_->cut[0]) {
    return designs_->whole.get();
  }
  return (left->hangs ? designs_->dead : designs_->cut)[left->without].get();
}

Guess WholeLaw::look(const Seen& seen)
{
  Guess         g;
  const State&  s = seen.formation;
  const Learnt& l = seen.learnt;
  g.x.load = {part(s, at::position), part(s, at::velocity), attitude(s).normalized(), part(s, at::body_rate)};
  g.d.mass = seen.outside.load_mass / vehicle_.load_mass - 1;
  g.d.wind = seen.outside.wind;
  strength_ = l.strength;
  g.d.force = l.push, g.d.soft = l.give - 1 / kStiffness;
  for (int i = 0; i < 4; ++i) {
    const UavState& u = l.uavs[i];
    g.x.uav[i] = {u.position, u.velocity, u.attitude, seen.heard[i].rate};
    g.d.longer[i] = l.length[i] - vehicle_.cable_length, g.d.shove[i] = l.uav_push[i];
    g.x.push[i] = this->pushOf(i, seen.heard[i]);
  }
  if (left_) {
    this->hanging(left_->without, seen, g);
  }
  return g;
}

void WholeLaw::hanging(int i, const Seen& seen, Guess& g) const
{
  if (design_->model().left().hangs) {
    g.d.force -= seen.learnt.tension[i] * part(seen.formation, at::cable(i));
  }
}

void WholeLaw::watch(const Seen& seen, Guess& guess, double dt)
{
  std::array<double, 4> stretch{};
  for (int i = 0; i < 4; ++i) {
    const Body &load = guess.x.load, &uav = guess.x.uav[i];
    stretch[i] = (load.p + load.q * vehicle_.load_hooks[i] - uav.p - uav.q * vehicle_.uav_hook).norm() - vehicle_.cable_length - guess.d.longer[i];
  }
  left_ = loss_.look(vehicle_, dt, seen.heard, told_, stretch, seen.learnt.tension);
  if (left_) {
    const Knot before = this->onTheWay(seen.time);
    design_ = this->designFor(left_);
    over_ = left_->hangs ? kOverHangs : kOverCut, over_from_ = lost_at_ = seen.time;
    jump_ = errorOf(before.x, design_->at(seen.time - start_).x);
    this->hanging(left_->without, seen, guess);
  }
}

Knot WholeLaw::onTheWay(double time) const
{
  Knot         k = design_->at(time - start_);
  const double s = (time - over_from_) / over_;
  if (s >= 0 && s < 1) {
    const double rest = 1 - s * s * s * (10 - 15 * s + 6 * s * s), rate = -30 * s * s * (1 - s) * (1 - s) / over_;
    Error        e = rest * jump_;
    for (int b = 0; b < 5; ++b) {
      const int at = b < 4 ? uavAt(b) : 0;
      e.segment<3>(at + 3) += rate * jump_.segment<3>(at);
    }
    k.x = moved(k.x, e);
  }
  return k;
}

Knot WholeLaw::wantedAt(double time) const
{
  Knot k = this->onTheWay(time);
  if (left_) {
    k.x.load.p += shift_, k.x.load.v += shift_v_;
    for (Body& b : k.x.uav) {
      b.p += shift_, b.v += shift_v_;
    }
  }
  return k;
}

void WholeLaw::giveWay(const Body& load, double time)
{
  if (!left_) {
    return;
  }
  shift_.setZero(), shift_v_.setZero();
  const Body  plan = this->onTheWay(time).x.load;
  const auto  beyond = [](const Vec3& off, double reach) {
    const double size = off.norm();
    return size > reach ? Vec3((1 - reach / size) * off) : Vec3(Vec3::Zero());
  };
  shift_ = beyond(load.p - plan.p, kReach), shift_v_ = beyond(load.v - plan.v, kReachSpeed);
}

void WholeLaw::keepApart(const World& x, World& want) const
{
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < i; ++j) {
      if (design_->model().left().hangs && !(design_->model().holds(i) && design_->model().holds(j))) {
        continue;
      }
      const Vec3   off = x.uav[i].p - x.uav[j].p;
      const double apart = std::max(off.norm(), 0.1), soon = apart + 0.25 * off.dot(x.uav[i].v - x.uav[j].v) / apart;
      const Vec3   push = std::clamp(kApart - soon, 0.0, 1.0) / apart * off;
      want.uav[i].p += push, want.uav[j].p -= push;
    }
  }
}

void WholeLaw::notTouch(const World& x, World& want, const World& later) const
{
  std::array<Vec3, 4> push;
  push.fill(Vec3::Zero());
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < i; ++j) {
      const Vec3   off = (x.uav[i].p - want.uav[i].p) - (x.uav[j].p - want.uav[j].p), speed = (x.uav[i].v - want.uav[i].v) - (x.uav[j].v - want.uav[j].v);
      const Vec3   now = x.uav[i].p - x.uav[j].p, then = later.uav[i].p - later.uav[j].p + off + kSoon * speed;
      const Vec3&  worse = now.norm() < then.norm() ? now : then;
      const double apart = std::max(worse.norm(), 0.1);
      const Vec3   by = std::clamp(kNear - apart, 0.0, 0.5) / apart * worse;
      push[i] += by, push[j] -= by;
    }
  }
  for (int i = 0; i < 4; ++i) {
    want.uav[i].p += 3.0 * push[i];
  }
}

Error WholeLaw::within(Error e) const
{
  const auto end = [&](int at, double most) { e.segment<3>(at) *= std::min(1.0, most / std::max(e.segment<3>(at).norm(), 1e-9)); };
  end(0, 1.0), end(3, 4.0), end(6, 1.0), end(9, 6.0);  // m, m/s, rad, rad/s
  return e;
}

void WholeLaw::upright(int i, Vec3& own, const Knot& want, const Gain& gain, const Error& fresh) const
{
  const int             a = uavAt(i);
  const Eigen::Matrix2d tilt = gain.x.block<2, 2>(3 * i + 1, a + 6).cast<double>(), rate = gain.x.block<2, 2>(3 * i + 1, a + 8).cast<double>();
  if (std::abs(tilt.determinant()) < 1e-6) {
    return;
  }
  const Eigen::Vector2d damping = rate * fresh.segment<2>(a + 8) + gain.x.block<2, 3>(3 * i + 1, a + 10).cast<double>() * fresh.segment<3>(a + 10);
  const Eigen::Vector2d planned = want.u.segment<2>(3 * i + 1);
  const Eigen::Vector2d wanted = fresh.segment<2>(a + 6) + tilt.inverse() * (own.tail<2>() - planned + damping);
  const double          size = wanted.norm(), kept = std::min(size, kTurnMost);
  const Eigen::Quaterniond& q = want.x.uav[i].q;
  Vec3                  up = q * turnBy(size > 1e-9 ? Vec3(kept / size * wanted.x(), kept / size * wanted.y(), 0) : Vec3(Vec3::Zero())) * Vec3::UnitZ();
  const double          angle = std::acos(std::clamp(up.z(), -1.0, 1.0));
  if (angle <= kTiltMost && kept == size) {
    return;
  }
  if (angle > kTiltMost) {
    const Eigen::Vector2d side = up.head<2>().normalized();
    up << std::sin(kTiltMost) * side, std::cos(kTiltMost);
  }
  const Vec3   to = q.conjugate() * up;  // in the frame of the reference: the turn that takes z there
  const double sine = std::hypot(to.x(), to.y());
  const Eigen::Vector2d allowed = sine > 1e-9 ? Eigen::Vector2d(std::atan2(sine, to.z()) / sine * Eigen::Vector2d(-to.y(), to.x())) : Eigen::Vector2d(0, 0);
  own.tail<2>() = planned - damping + tilt * (allowed - fresh.segment<2>(a + 6));
}

double WholeLaw::slack(int i, const World& x, const Unknown& d, double now)
{
  if (!design_->model().left().hangs || !design_->model().holds(i)) {
    return 0.0;
  }
  if (design_->model().pull(x.load, x.uav[i], i, d).tension < 0.6) {
    slack_[i] = now;
  }
  return std::clamp(1.0 - (now - slack_[i]) / kBack, 0.0, 1.0);
}

Vec3 WholeLaw::single(int i, const World& mine, const Knot& want, const Unknown& d) const
{
  const Body &me = mine.uav[i], &to = want.x.uav[i];
  const Pull  line = design_->model().pull(mine.load, me, i, d);
  const Vec3  pull = line.tension * line.direction;
  Vec3        force = to.q * Vec3(0, 0, want.x.push[i].thrust) - d.shove[i].cwiseMax(-30.0).cwiseMin(30.0) + vehicle_.uav_mass * (8.0 * (to.p - me.p) + 5.0 * (to.v - me.v));
  force.z() = std::max(force.z(), 10.0);
  force.head<2>() *= std::min(1.0, std::tan(kTiltMost) * force.z() / std::max(force.head<2>().norm(), 1e-9));
  const Vec3   up = me.q * Vec3::UnitZ(), axis = me.q.conjugate() * up.cross(force.normalized());
  const double sine = axis.norm();
  const Vec3   error = sine > 1e-9 ? Vec3(std::atan2(sine, up.dot(force.normalized())) / sine * axis) : Vec3(Vec3::Zero());
  const Eigen::Quaterniond heading = tiltOf(me.q, to.q).heading;
  const Vec3   spin = 220.0 * error + 26.0 * (heading.conjugate() * to.w - me.w);
  const Vec3   torque = heading * (vehicle_.uav_inertia.cwiseProduct(spin) - vehicle_.uav_hook.cross(me.q.conjugate() * pull));
  return {force.dot(up), torque.x(), torque.y()};
}

Params WholeLaw::known(const Unknown& d, const World& want) const
{
  Unknown    all = d;
  const Unknown& base = design_->base(last_ - start_);
  // what the cables can hold: they do not push, and the aircraft must not chase a force that is soon over
  const double weight = vehicle_.load_mass * vehicle_.gravity - base.force.z();
  all.force -= base.force;
  all.force.z() = std::clamp(all.force.z(), -weight, 0.5 * weight);
  all.force.head<2>() *= std::min(1.0, 0.6 * weight / std::max(all.force.head<2>().norm(), 1e-9));
  const auto rest = [&](double area, const Vec3& v) {
    const double n = v.norm();
    const Vec3   slope = 0.5 * vehicle_.air_density * area * (n * d.wind + (n > 1e-6 ? Vec3(v * v.dot(d.wind) / n) : Vec3::Zero()));
    return Vec3(vehicle_.drag(area, v, d.wind) - vehicle_.drag(area, v, Vec3::Zero()) - slope);
  };
  all.force += rest(vehicle_.load_area, want.load.v);
  for (int i = 0; i < 4; ++i) {
    all.shove[i] += rest(vehicle_.uav_area, want.uav[i].v);
  }
  return vectorOf(all);
}

void WholeLaw::ahead(Guess& g, double from, double to) const
{
  const int count = std::clamp(static_cast<int>(std::ceil((to - from) / 0.0025 - 1e-6)), 0, 20);
  for (int k = 0; k < count; ++k) {
    const double   dt = (to - from) / count, t = from + k * dt;
    const Knot     want = this->wantedAt(t);
    const Gain     gain = design_->gainAt(t - start_, gentle_);
    const Commands u = want.u - gain.x.cast<double>() * this->within(errorOf(g.x, want.x)) - gain.d.cast<double>() * this->known(g.d, want.x);
    g.x = design_->model().step(g.x, u, g.d, dt);
  }
}

Rotors WholeLaw::rotors(int i, const Body& me, const Vec3& command, const Body& want) const
{
  const Tilt   tilt = tiltOf(me.q, want.q);
  Vec3         torque = tilt.heading.conjugate() * Vec3(command[1], command[2], 0);
  const Vec3   nose = me.q * Vec3::UnitX(), up = me.q * Vec3::UnitZ();
  const double level = std::clamp((up.z() - 0.87) / 0.07, 0.0, 1.0);
  const double heading = -4.0 * level * std::atan2(nose.y(), nose.x()) - 4.0 * me.w.z();
  torque.z() = std::clamp(vehicle_.uav_inertia.z() * heading, -0.1, 0.1);
  return allocate(vehicle_, std::max(command[0], kLeast) / strength_[i], torque / strength_[i]);
}

}  // namespace slung_load::whole
