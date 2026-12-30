#pragma once

/// @file
/// Riccati: one gain for the whole system, looked up along the plan at 1 kHz.
///
///   u = u_plan(t) - K(t) (x - x_plan(t)) - K_d(t) d
///
/// x: the load, the aircraft as rigid bodies, their rotors. d: what no file knows, as the filter estimates it. Each aircraft can work out its own
/// part: it takes itself from its own sensors at once, and all others from what is heard, moved on to now with the model and the same gain.

#include "law.h"
#include "riccati_design.h"
#include "riccati_filter.h"

#include <functional>

namespace slung_load::lab::riccati {

/// What is known of the whole system at one time.
struct Guess
{
  World   x;
  Unknown d;
};

class Riccati : public Law
{
public:
  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    design_ = designFor(vehicle, plan, knob("stiffness", kStiffness)), start_ = start, vehicle_ = vehicle;
    factor_.fill(1.0);
    more_.setZero(), dual_.setZero();
    gentle_ = 0;
    shift_.setZero(), shift_v_.setZero(), force_.setZero();
    slack_.fill(-1e9), others_ = stray_ = -1e9;
    joint_.emplace(vehicle);
    joined_ = knob("joint", 1) > 0;
  }

  Thrusts step(const Sight& sight) override
  {
    const double t = sight.time - start_;
    Guess        guess = this->look(sight);
    for (int i = 0; !joined_ && i < 4; ++i) {
      this->learn(i, sight.own[i], guess);
    }
    if (force_rate_ > 0) {  // what pushes the load all at once is answered in time, not at once: four cables cannot
      const Vec3 change = guess.d.force - force_;
      force_ += change * std::min(1.0, 0.001 * force_rate_ / std::max(change.norm(), 1e-9));
      guess.d.force = force_;
    }
    this->ahead(guess, at_ - start_, t);
    guess_ = guess;
    if (oracle) {
      oracle(guess);
    }

    // what the model does not explain, in newtons, says how far it is to be trusted
    double strange = joined_ ? joint_->strange() : 0.0;
    strange = std::clamp((strange - strange_from_) / (strange_to_ - strange_from_), 0.0, 1.0);
    strange = std::max(strange, std::clamp((sight.time - sight.formation_time - 0.05) / 0.1, 0.0, 1.0));
    gentle_ += 0.001 / (strange > gentle_ ? 0.02 : 1.0) * (strange - gentle_);  // at once, and back in its own time
    this->moveAlong(guess.x.load, design_->at(t).x.load);
    const Knot   want = this->wantedAt(t);
    const Gain   gain = design_->gainAt(t, gentle_);
    const Error  shared = errorOf(guess.x, want.x);
    this->tighten(t, shared, this->known(guess.d, want.x));
    const Beside d = this->known(guess.d, want.x);
    const Commands u = want.u - gain.x.cast<double>() * shared - gain.d.cast<double>() * d;
    Thrusts      result;
    for (int i = 0; i < 4; ++i) {
      if (sight.heard[i].tension && *sight.heard[i].tension < 0.6) {
        others_ = sight.time;
      }
      // an aircraft that is nowhere near its place is no part of a formation either, and the others must not go after it
      if ((guess.x.uav[i].p - want.x.uav[i].p).norm() > stray_most_) {
        stray_ = sight.time;
      }
    }
    for (int i = 0; i < 4; ++i) {
      // in the place of what others think of this aircraft, what it knows itself
      World mine = guess.x;
      mine.uav[i] = this->bodyOf(sight.own[i].state);
      mine.push[i] = this->pushOf(i, sight.own[i].felt);
      const int             a = uavAt(i);
      const Error           fresh = errorOf(mine, want.x);
      Vec3                  own = u.segment<3>(3 * i) - gain.x.block<3, kUav>(3 * i, a).cast<double>() * own_ * (fresh - shared).segment<kUav>(a);
      this->upright(i, own, want, gain, fresh);
      if (const double alone = this->alone(i, sight.own[i], sight.time); alone > 0) {
        own += alone * (this->single(i, sight.own[i], mine, want, guess.d) - own);
      }
      last_.segment<3>(3 * i) = own;
      result[i] = this->rotors(i, sight.own[i].state, own, want.x.uav[i]);
    }
    return result;
  }

  const Guess&    guess() const { return guess_; }
  const std::optional<Joint>& joint() const { return joint_; }
  const Design&   design() const { return *design_; }
  double gentle() const { return gentle_; }
  const Eigen::Vector4d& more() const { return more_; }
  const Commands& last() const { return last_; }  ///< what it commanded, but for the heading
  /// For experiments only: puts the truth in the place of a part of the guess.
  std::function<void(Guess&)> oracle{};

protected:
  Body bodyOf(const UavState& s) const { return {s.position, s.velocity, s.attitude, s.rate}; }

  Pushing pushOf(int i, const Felt& felt) const
  {
    Rotors given;
    for (int r = 0; r < 4; ++r) {
      given[r] = factor_[i] * vehicle_.thrustOf(felt.rotor_speeds[r]);
    }
    const Eigen::Vector4d all = wrench(vehicle_, given);
    return {all[0], all.tail<3>()};
  }

  Guess look(const Sight& sight)
  {
    Guess g;
    at_formation_ = sight.formation_time;
    wire_ = std::min(wire_, sight.time - sight.formation_time);
    if (joined_) {
      if (sight.heard[0].felt.accelerometer != last_heard_) {  // the filters behind it run at 500 Hz
        last_heard_ = sight.heard[0].felt.accelerometer;
        joint_->take({sight.time - wire_, sight.heard, sight.formation_time > last_formation_ + 1e-4 ? std::optional(sight.formation) : std::nullopt, sight.outside});
        last_formation_ = sight.formation_time;
      }
      if (joint_->started()) {
        factor_ = joint_->factors();
        at_ = joint_->time();
        return {joint_->world(), joint_->unknown()};
      }
    }
    at_ = sight.formation_time;
    const State& s = sight.formation;
    g.x.load = {part(s, at::position), part(s, at::velocity), attitude(s).normalized(), part(s, at::body_rate)};
    for (int i = 0; i < 4; ++i) {
      g.x.uav[i] = this->bodyOf(sight.heard[i].state);
      g.x.push[i] = this->pushOf(i, sight.heard[i].felt);
    }
    g.d.mass = sight.outside.load_mass / vehicle_.load_mass - 1;
    g.d.wind = sight.outside.wind;
    return g;
  }

  /// Says how much more each cable should pull, so that none will be slack: the least that keeps what the closed loop is going to do above a floor.
  /// A small quadratic program over a second ahead, solved through its dual, which goes on from where it was a step ago.
  void tighten(double t, const Error& e, Beside d)
  {
    if (floor_ <= 0) {
      return;
    }
    const Outlook& out = design_->outlookAt(t);
    d.tail<4>().setZero();
    const Eigen::Matrix<float, Outlook::kRows, 1> pulls = out.planned + out.x * e.cast<float>() + out.d * d.cast<float>();
    Eigen::Vector4f                               z = Eigen::Vector4f::Zero();
    const auto                                    by = out.d.rightCols<4>();
    for (int j = 0; j < Outlook::kRows; ++j) {
      z += dual_[j] * by.row(j).transpose();
    }
    for (int sweep = 0; sweep < 10; ++sweep) {
      for (int j = 0; j < Outlook::kRows; ++j) {
        const float lacks = std::min(static_cast<float>(floor_), out.planned[j]) - pulls[j] - by.row(j).dot(z);
        const float next = std::max(0.0f, dual_[j] + (lacks - soft_ * dual_[j]) / (by.row(j).squaredNorm() + soft_));
        z += (next - dual_[j]) * by.row(j).transpose();
        dual_[j] = next;
      }
    }
    const Eigen::Vector4d wanted = z.cast<double>().cwiseMax(-more_most_).cwiseMin(more_most_);
    more_ += 0.001 / 0.03 * (wanted - more_);
  }

  /// The torque that the gain asks for is that of a tilt which it wants and has not. That tilt can be read back from it, and is kept within
  /// a cone about upright: far off the plan the straight line of the gain would else turn an aircraft over.
  void upright(int i, Vec3& own, const Knot& want, const Gain& gain, const Error& fresh) const
  {
    const int             a = uavAt(i);
    const Eigen::Matrix2d tilt = gain.x.block<2, 2>(3 * i + 1, a + 6).cast<double>(), rate = gain.x.block<2, 2>(3 * i + 1, a + 8).cast<double>();
    const Eigen::Vector2d damping = rate * fresh.segment<2>(a + 8) + gain.x.block<2, 3>(3 * i + 1, a + 10).cast<double>() * fresh.segment<3>(a + 10);
    const Eigen::Vector2d planned = want.u.segment<2>(3 * i + 1);
    const Eigen::Vector2d wanted = fresh.segment<2>(a + 6) + tilt.inverse() * (own.tail<2>() - planned + damping);
    const double          size = wanted.norm(), kept = std::min(size, turn_most_);
    const Eigen::Quaterniond& q = want.x.uav[i].q;
    Vec3                  up = q * turnBy(size > 1e-9 ? Vec3(kept / size * wanted.x(), kept / size * wanted.y(), 0) : Vec3(Vec3::Zero())) * Vec3::UnitZ();
    const double          angle = std::acos(std::clamp(up.z(), -1.0, 1.0));
    if (angle <= tilt_most_ && kept == size) {
      return;
    }
    if (angle > tilt_most_) {
      const Eigen::Vector2d side = up.head<2>().normalized();
      up << std::sin(tilt_most_) * side, std::cos(tilt_most_);
    }
    const Vec3   to = q.conjugate() * up;  // in the frame of the reference: the turn that takes z there
    const double sine = std::hypot(to.x(), to.y());
    const Eigen::Vector2d allowed = sine > 1e-9 ? Eigen::Vector2d(std::atan2(sine, to.z()) / sine * Eigen::Vector2d(-to.y(), to.x())) : Eigen::Vector2d(0, 0);
    own.tail<2>() = planned - damping + tilt * (allowed - fresh.segment<2>(a + 6));
  }

  /// The whole formation may be anywhere: moved as one, nothing pulls otherwise. So when the load is further from its plan than the gain is made for, the plan
  /// goes with it, all but the last bit, and is brought back at the pace of that bit. The gain never sees more.
  void moveAlong(const Body& load, const Body& plan)
  {
    const auto beyond = [](const Vec3& off, double reach, double most) {
      const double size = off.norm();
      return size > reach ? Vec3(off / size * std::min(size - reach, most)) : Vec3(Vec3::Zero());
    };
    shift_ = reach_ > 0 ? beyond(load.p - plan.p, reach_, shift_most_) : Vec3::Zero();
    shift_v_ = reach_v_ > 0 ? beyond(load.v - plan.v, reach_v_, 2.0) : Vec3::Zero();
  }
  Knot wantedAt(double t) const
  {
    Knot       k = design_->at(t);
    const auto move = [this](Body& b) { b.p += shift_, b.v += shift_v_; };
    move(k.x.load);
    std::ranges::for_each(k.x.uav, move);
    return k;
  }

  /// An aircraft whose cable is slack is no part of the system that the gain is made for: 1. From then on until its cable has been taut for a while it goes back
  /// to 0. A cable that snaps tight swings, and the gain must not meet that swing with all it has.
  double alone(int i, const Aircraft& a, double now)
  {
    if (a.tension && *a.tension < 0.6) {
      slack_[i] = now;
    }
    const auto share = [&](double since) { return back_ <= 0 ? 0.0 : std::clamp(1.0 - (now - since) / back_, 0.0, 1.0); };
    // without the load's own estimator, what is known of the load is too little for the gain: each holds its part of the plan
    const double old = std::clamp((now - at_formation_ - 0.1) / 0.3, 0.0, 1.0);
    return std::max({share(slack_[i]), together_ * share(others_), blind_ * old, std::clamp(1.5 - (now - stray_), 0.0, 1.0)});
  }

  /// One aircraft by itself: along its own part of the plan, with the pull that its cable has.
  Vec3 single(int i, const Aircraft& a, const World& mine, const Knot& want, const Unknown& d) const
  {
    const Body &me = mine.uav[i], &to = want.x.uav[i];
    const Pull  planned = design_->model().pull(want.x.load, to, i, design_->base()), line = design_->model().pull(mine.load, me, i, d);
    const Vec3  shift = follow_ * (mine.load.p - want.x.load.p).cwiseMax(-1.0).cwiseMin(1.0);
    // The cable counts as it was planned: where it pulls more, the aircraft gives way, and four on one load do not fight each other
    const Vec3  pull = a.tension.value_or(planned.tension) * (a.tension ? line : planned).direction;
    Vec3        force = to.q * Vec3(0, 0, want.x.push[i].thrust) + give_ * (planned.tension * planned.direction - pull) - d.shove[i].cwiseMax(-8.0).cwiseMin(8.0) + vehicle_.uav_mass * (8.0 * (to.p + shift - me.p) + 5.0 * (to.v - me.v));
    force.z() = std::max(force.z(), 10.0);
    force.head<2>() *= std::min(1.0, std::tan(tilt_most_) * force.z() / std::max(force.head<2>().norm(), 1e-9));
    const Vec3   up = me.q * Vec3::UnitZ(), axis = me.q.conjugate() * up.cross(force.normalized());
    const double sine = axis.norm();
    const Vec3   error = sine > 1e-9 ? Vec3(std::atan2(sine, up.dot(force.normalized())) / sine * axis) : Vec3(Vec3::Zero());
    const Eigen::Quaterniond heading = tiltOf(me.q, to.q).heading;
    const Vec3   spin = 220.0 * error + 26.0 * (heading.conjugate() * to.w - me.w);
    const Vec3   torque = heading * (vehicle_.uav_inertia.cwiseProduct(spin) - vehicle_.uav_hook.cross(me.q.conjugate() * pull));
    return {force.dot(up), torque.x(), torque.y()};
  }

  /// The gain is made in still air, where the drag has a slope only as far as things move. The rest of what a wind does, the square of it, counts as a force.
  Beside known(const Unknown& d, const World& want) const
  {
    Unknown    all = d;
    all.soft -= design_->base().soft;
    // what four cables can hold: they do not push, and the aircraft must not chase a force that is soon over
    const double weight = vehicle_.load_mass * vehicle_.gravity;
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
    return feed_ * (Beside() << vectorOf(all), more_).finished();
  }

  /// How strong the rotors of an aircraft are: what it feels along its z, less its cable.
  void learn(int i, const Aircraft& a, const Guess& g)
  {
    if (!a.tension) {
      return;
    }
    double thrust = 0;
    for (double speed : a.felt.rotor_speeds) {
      thrust += vehicle_.thrustOf(speed);
    }
    const Pull line = design_->model().pull(g.x.load, g.x.uav[i], i, g.d);
    const Vec3 rest = vehicle_.uav_mass * a.felt.accelerometer - *a.tension * (a.state.attitude.conjugate() * line.direction);
    if (thrust > 10 && rest.allFinite()) {
      factor_[i] += 0.001 / 1.0 * (std::clamp(rest.z() / thrust, 0.75, 1.25) - factor_[i]);
    }
  }

  /// Moves the guess on from one time to another, as the model and this very law would.
  void ahead(Guess& g, double from, double to) const
  {
    if (!on_time_) {
      return;
    }
    const int count = std::clamp(static_cast<int>(std::ceil((to - from) / 0.0025 - 1e-6)), 0, 20);
    for (int k = 0; k < count; ++k) {
      const double   dt = (to - from) / count, t = from + k * dt;
      const Knot     want = this->wantedAt(t);
      const Gain     gain = design_->gainAt(t, gentle_);
      const Commands u = want.u - gain.x.cast<double>() * errorOf(g.x, want.x) - gain.d.cast<double>() * this->known(g.d, want.x);
      g.x = design_->model().step(g.x, u, g.d, dt);
    }
  }

  Rotors rotors(int i, const UavState& state, const Vec3& command, const Body& want) const
  {
    const Tilt   tilt = tiltOf(state.attitude, want.q);
    Vec3         torque = tilt.heading.conjugate() * Vec3(command[1], command[2], 0);
    const Vec3   nose = state.attitude * Vec3::UnitX(), up = state.attitude * Vec3::UnitZ();
    const double level = std::clamp((up.z() - 0.87) / 0.07, 0.0, 1.0);
    const double heading = -4.0 * level * std::atan2(nose.y(), nose.x()) - 4.0 * state.rate.z();
    torque.z() = std::clamp(vehicle_.uav_inertia.z() * heading, -0.1, 0.1);
    return allocate(vehicle_, std::max(command[0], knob_least_) / factor_[i], torque / factor_[i]);
  }

  std::shared_ptr<const Design> design_;
  Vehicle                       vehicle_{};
  double                        tilt_most_{knob("tilt_most", 78.0) / 57.3}, turn_most_{knob("turn_most", 60.0) / 57.3};  ///< from upright, and from the plan
  double                        back_{knob("back", 0.15)}, follow_{knob("follow", 0.0)};  ///< s; of the load's way from the plan, how much a single aircraft goes with it
  double                        floor_{knob("floor", 0.0)}, more_most_{knob("more_most", 15.0)};  ///< N, that a cable is to keep; and the most that is asked for
  float                         soft_{static_cast<float>(knob("soft", 0.05))};
  Eigen::Vector4d               more_{Eigen::Vector4d::Zero()};
  Eigen::Matrix<float, Outlook::kRows, 1> dual_{Eigen::Matrix<float, Outlook::kRows, 1>::Zero()};
  double                        reach_{knob("reach", 0.0)}, reach_v_{knob("reach_v", 0.0)}, shift_most_{knob("shift_most", 0.5)};  ///< m, m/s, m
  double                        force_rate_{knob("force_rate", 0.0)};  ///< N/s
  Vec3                          force_{Vec3::Zero()};
  Vec3                          shift_{Vec3::Zero()}, shift_v_{Vec3::Zero()};
  double                        gentle_{0}, strange_from_{knob("strange_from", 1.5)}, strange_to_{knob("strange_to", 4.0)};  ///< N
  double                        give_{knob("give", 0.0)};
  double                        feed_{knob("feed", 1.0)}, own_{knob("own", 1.0)};  ///< switches, to see what a part is worth
  bool                          on_time_{knob("ahead", 1.0) > 0};
  double                        stray_most_{knob("stray", 0.7)}, stray_{-1e9};  ///< m, s
  double                        blind_{knob("blind", 0.5)}, at_formation_{0};
  double                        together_{knob("together", 0.0)}, others_{-1e9};
  std::array<double, 4>         slack_{-1e9, -1e9, -1e9, -1e9};
  double                        start_{0}, knob_least_{knob("least", 8.0)};
  std::optional<Joint>          joint_;
  bool                          joined_{true};
  double                        wire_{1.0}, at_{0}, last_formation_{-1e9};  ///< at_: the time of what is known of the others
  Vec3                          last_heard_{Vec3::Zero()};
  std::array<double, 4>         factor_{1, 1, 1, 1};
  Guess                         guess_{};
  Commands                      last_{Commands::Zero()};
};

}  // namespace slung_load::lab::riccati
