#pragma once

/// @file
/// Whole: one gain for the whole system, looked up along the plan at 1 kHz, on one filter that knows everything.
///
///   u = u_plan(t) - K(t) (x - x_plan(t)) - K_d(t) d
///
/// x: the load, the aircraft as rigid bodies, their rotors. d: what no file knows, as the filter (lab/joint_filter.h, ESTIMATOR=joint) has learnt it. Each
/// aircraft can work out its own part: how it lies and turns and what its rotors do it takes from its own sensors at once, and all else from what
/// is heard, moved on to now with the model and the same gain.
///
/// A cable that breaks and an aircraft whose rotors stop are found, and from then on the gain is the one that was made for the three that are left.

#include "law.h"
#include "whole_design.h"

#ifdef JOINT_STAGES
#include "joint_filter.h"
#define WHOLE_STAGE(name) const Stage stage(name)
#else
#define WHOLE_STAGE(name)
#endif

namespace slung_load::lab::whole {

/// What is known of the whole system at one time.
struct Guess
{
  World   x;
  Unknown d;
};

/// Finds out that an aircraft no longer carries its part, from what everybody hears.
class Loss
{
public:
  /// @p last: what the rotors were told in the last step. @p stretch: m, by which a cable is longer than it is without a pull.
  std::optional<Left> look(const Vehicle& vehicle, double dt, const std::array<Aircraft, 4>& heard, const Thrusts& last, const std::array<double, 4>& stretch,
                           const std::array<double, 4>& tension)
  {
    for (int i = 0; i < 4; ++i) {
      double wanted = 0, given = 0;
      for (int r = 0; r < 4; ++r) {  // up slower than any rotor, and down at once: a healthy one gives at least this
        wanted_[i][r] = std::min(last[i][r], wanted_[i][r] + dt / kSlow * (last[i][r] - wanted_[i][r]));
        wanted += wanted_[i][r], given += vehicle.thrustOf(heard[i].felt.rotor_speeds[r]);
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

private:
  static constexpr double kSlow = 0.1;          // s
  static constexpr double kStretched = 0.02, kFar = 0.15;  // m: a whole cable that is 2 cm too long pulls with 10 N or more
  static constexpr double kSoon = 0.25;         // s
  Thrusts                 wanted_{};
  std::array<double, 4>   still_{}, loose_{}, pulled_{};
};

class Whole : public Law
{
public:
  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    designs_ = designsFor(vehicle, plan), design_ = designs_->whole.get(), start_ = start, vehicle_ = vehicle;
  }

  Thrusts step(const Sight& sight) override
  {
    const double t = sight.time - start_;
    Guess        guess;
    {
      WHOLE_STAGE("law: look");
      guess = this->look(sight);
    }
    if (t > 0 && design_ == designs_->whole.get() && designs_->cut[0]) {
      this->watch(sight, guess, t);
    }
    {
      WHOLE_STAGE("law: on to now");
      this->ahead(guess, sight.formation_time - start_, t);
    }
    WHOLE_STAGE("law: gain and rotors");
    guess_ = guess;

    // what the model does not explain, in newtons, says how far it is to be trusted
    double strange = (guess.d.force - design_->base().force).norm();
    for (const Vec3& shove : guess.d.shove) {
      strange = std::max(strange, shove.norm());
    }
    strange = std::clamp((strange - strange_from_) / (strange_to_ - strange_from_), 0.0, 1.0);
    gentle_ += 0.001 / (strange > gentle_ ? 0.02 : 1.0) * (strange - gentle_);  // at once, and back in its own time
    this->giveWay(guess.x.load, t);
    Knot want = this->wantedAt(t);
    if (lost_at_ < 1e8) {
      this->keepApart(guess.x, want.x);
    } else if (near_ > 0) {
      this->notTouch(guess.x, want.x, design_->at(t + kSoon).x);
    }
    const Gain     gain = design_->gainAt(t, gentle_);
    const Error    shared = this->within(errorOf(guess.x, want.x));
    const Commands u = want.u - gain.x.cast<double>() * shared - gain.d.cast<double>() * this->known(guess.d, want.x);
    Thrusts        result;
    const double   blind = std::clamp((sight.time - sight.formation_time - 0.1) / 0.3, 0.0, 1.0);  // nobody has known for so long where the load is
    for (int i = 0; i < 4; ++i) {
      // in the place of what others think of this aircraft, what it knows itself
      World mine = guess.x;
      if (own_ > 0) {
        mine.uav[i].q = own_q_[i], mine.uav[i].w = sight.own[i].state.rate;
        mine.push[i] = this->pushOf(i, sight.own[i].felt);
      }
      const int   a = uavAt(i);
      const Error fresh = this->within(errorOf(mine, want.x));
      Vec3        own = u.segment<3>(3 * i) - gain.x.block<3, kUav>(3 * i, a).cast<double>() * (fresh - shared).segment<kUav>(a);
      this->upright(i, own, want, gain, fresh);
      if (const double alone = std::max(blind, this->slack(i, guess.x, guess.d, sight.time)); alone > 0) {
        own += alone * (this->single(i, mine, want, guess.d) - own);
      }
      result[i] = this->rotors(i, mine.uav[i], own, want.x.uav[i]);
    }
    return told_ = result;
  }

  const Guess&  guess() const { return guess_; }
  const Design& design() const { return *design_; }
  double        gentle() const { return gentle_; }
  double        lostAt() const { return lost_at_; }  ///< s, when it found that an aircraft or a cable is gone; before that, 1e9

protected:
  Pushing pushOf(int i, const Felt& felt) const
  {
    Rotors given;
    for (int r = 0; r < 4; ++r) {
      given[r] = strength_[i] * vehicle_.thrustOf(felt.rotor_speeds[r]);
    }
    const Eigen::Vector4d all = wrench(vehicle_, given);
    return {all[0], all.tail<3>()};
  }

  Guess look(const Sight& sight)
  {
    Guess        g;
    const State& s = sight.formation;
    g.x.load = {part(s, at::position), part(s, at::velocity), attitude(s).normalized(), part(s, at::body_rate)};
    g.d.mass = sight.outside.load_mass / vehicle_.load_mass - 1;
    g.d.wind = sight.outside.wind;
    if (sight.learnt) {
      const Learnt& l = *sight.learnt;
      strength_ = l.strength;
      g.d.force = l.push, g.d.soft = l.give - 1 / kStiffness;
      for (int i = 0; i < 4; ++i) {
        const UavState& u = l.uavs[i];
        g.x.uav[i] = {u.position, u.velocity, u.attitude, sight.heard[i].state.rate};
        g.d.longer[i] = l.length[i] - vehicle_.cable_length, g.d.shove[i] = l.uav_push[i];
        own_q_[i] = (u.attitude * (sight.heard[i].state.attitude.conjugate() * sight.own[i].state.attitude)).normalized();
      }
    } else {
      for (int i = 0; i < 4; ++i) {
        const UavState& u = sight.heard[i].state;
        g.x.uav[i] = {u.position, u.velocity, u.attitude, u.rate}, own_q_[i] = sight.own[i].state.attitude;
      }
    }
    for (int i = 0; i < 4; ++i) {
      g.x.push[i] = this->pushOf(i, sight.heard[i].felt);
    }
    if (const int gone = design_->model().left().without; gone >= 0) {
      this->hanging(gone, sight, g);
    }
    return g;
  }

  /// What an aircraft that hangs on the load pulls with.
  void hanging(int i, const Sight& sight, Guess& g) const
  {
    if (design_->model().left().hangs) {
      const double tension = sight.learnt ? sight.learnt->tension[i] : sight.heard[i].tension.value_or(0.0);
      g.d.force -= tension * part(sight.formation, at::cable(i));
    }
  }

  void watch(const Sight& sight, Guess& guess, double t)
  {
    std::array<double, 4> stretch{}, tension{};
    for (int i = 0; i < 4; ++i) {
      const Body &load = guess.x.load, &uav = guess.x.uav[i];
      stretch[i] = (load.p + load.q * vehicle_.load_hooks[i] - uav.p - uav.q * vehicle_.uav_hook).norm() - vehicle_.cable_length - guess.d.longer[i];
      tension[i] = sight.learnt ? sight.learnt->tension[i] : 1e9;
    }
    if (const auto left = loss_.look(vehicle_, 0.001, sight.heard, told_, stretch, tension)) {
      const Knot before = design_->at(t);
      design_ = (left->hangs ? designs_->dead : designs_->cut)[left->without].get();
      over_ = left->hangs ? over_hangs_ : over_;
      jump_ = errorOf(before.x, design_->at(t).x), lost_at_ = t;
      this->hanging(left->without, sight, guess);
    }
  }

  /// The motion that is flown. After a loss it goes from the old one to that of the three that are left.
  Knot wantedAt(double t) const
  {
    Knot         k = design_->at(t);
    const double s = (t - lost_at_) / over_;
    if (s >= 0 && s < 1) {
      const double rest = 1 - s * s * s * (10 - 15 * s + 6 * s * s), rate = -30 * s * s * (1 - s) * (1 - s) / over_;
      Error        e = rest * jump_;
      for (int b = 0; b < 5; ++b) {
        const int at = b < 4 ? uavAt(b) : 0;
        e.segment<3>(at + 3) += rate * jump_.segment<3>(at);
      }
      k.x = moved(k.x, e);
    }
    if (lost_at_ < 1e8) {
      k.x.load.p += shift_, k.x.load.v += shift_v_;
      for (Body& b : k.x.uav) {
        b.p += shift_, b.v += shift_v_;
      }
    }
    return k;
  }

  /// The formation may be anywhere: moved as one, nothing pulls otherwise. After a loss the load can be further from its plan than the gain is made for. Then all of the
  /// plan goes with it but for the last bit, and comes back at the pace of that bit.
  void giveWay(const Body& load, double t)
  {
    if (lost_at_ > 1e8) {
      return;
    }
    shift_.setZero(), shift_v_.setZero();
    const Body& plan = this->wantedAt(t).x.load;
    const auto  beyond = [](const Vec3& off, double reach) {
      const double size = off.norm();
      return size > reach ? Vec3((1 - reach / size) * off) : Vec3(Vec3::Zero());
    };
    shift_ = beyond(load.p - plan.p, reach_), shift_v_ = beyond(load.v - plan.v, reach_v_);
  }

  /// On the way to their new places two aircraft may come near to each other. Then what they are to fly moves apart. (With all four it does harm: in the loop they are planned near.)
  void keepApart(const World& x, World& want) const
  {
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < i; ++j) {
        if (design_->model().left().hangs && !(design_->model().holds(i) && design_->model().holds(j))) {
          continue;
        }
        const Vec3   off = x.uav[i].p - x.uav[j].p;
        const double apart = std::max(off.norm(), 0.1), soon = apart + 0.25 * off.dot(x.uav[i].v - x.uav[j].v) / apart;
        const Vec3   push = std::clamp(apart_ - soon, 0.0, 1.0) / apart * off;
        want.uav[i].p += push, want.uav[j].p -= push;
      }
    }
  }

  /// With all four they are planned near to each other for a moment, and that is no reason to do anything. But when what they are off by is about to bring two of them so near that
  /// their rotors could touch, what they are to fly moves apart by that much.
  static constexpr double kSoon = 0.25;  // s
  void notTouch(const World& x, World& want, const World& later) const
  {
    std::array<Vec3, 4> push;
    push.fill(Vec3::Zero());
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < i; ++j) {
        const Vec3   off = (x.uav[i].p - want.uav[i].p) - (x.uav[j].p - want.uav[j].p), speed = (x.uav[i].v - want.uav[i].v) - (x.uav[j].v - want.uav[j].v);
        const Vec3   now = x.uav[i].p - x.uav[j].p, then = later.uav[i].p - later.uav[j].p + off + kSoon * speed;
        const Vec3&  worse = now.norm() < then.norm() ? now : then;
        const double apart = std::max(worse.norm(), 0.1);
        const Vec3   by = std::clamp(near_ - apart, 0.0, 0.5) / apart * worse;
        push[i] += by, push[j] -= by;
      }
    }
    for (int i = 0; i < 4; ++i) {
      want.uav[i].p += near_push_ * push[i];
    }
  }

  /// A load that is far off its plan is not brought back faster by pulling harder: its cables are slack or soon will be. What the gain sees of it ends somewhere.
  Error within(Error e) const
  {
    const auto end = [&](int at, double most) { e.segment<3>(at) *= std::min(1.0, most / std::max(e.segment<3>(at).norm(), 1e-9)); };
    end(0, load_p_most_), end(3, load_v_most_), end(6, load_turn_most_), end(9, load_rate_most_);
    return e;
  }

  /// The torque that the gain asks for is that of a tilt which it wants and has not. That tilt can be read back from it, and is kept within
  /// a cone about upright: far off the plan the straight line of the gain would else turn an aircraft over.
  void upright(int i, Vec3& own, const Knot& want, const Gain& gain, const Error& fresh) const
  {
    const int             a = uavAt(i);
    const Eigen::Matrix2d tilt = gain.x.block<2, 2>(3 * i + 1, a + 6).cast<double>(), rate = gain.x.block<2, 2>(3 * i + 1, a + 8).cast<double>();
    if (std::abs(tilt.determinant()) < 1e-6) {
      return;
    }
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

  /// With 4 kg swinging below, the load may be thrown up between the aircraft, and those whose cables it leaves slack are far from where the gain is made for: they go to their
  /// places by themselves: 1, and back to 0 over some time after the cable has closed. (With four aircraft, or a cable cut, the gain alone does better.)
  double slack(int i, const World& x, const Unknown& d, double now)
  {
    if (!design_->model().left().hangs || !design_->model().holds(i)) {
      return 0.0;
    }
    if (design_->model().pull(x.load, x.uav[i], i, d).tension < 0.6) {
      slack_[i] = now;
    }
    return std::clamp(1.0 - (now - slack_[i]) / back_, 0.0, 1.0);
  }

  /// One aircraft by itself: along its own part of the plan, with the pull that its cable has.
  Vec3 single(int i, const World& mine, const Knot& want, const Unknown& d) const
  {
    const Body &me = mine.uav[i], &to = want.x.uav[i];
    const Pull  line = design_->model().pull(mine.load, me, i, d);
    const Vec3  pull = line.tension * line.direction;
    Vec3        force = to.q * Vec3(0, 0, want.x.push[i].thrust) - d.shove[i].cwiseMax(-30.0).cwiseMin(30.0) + vehicle_.uav_mass * (8.0 * (to.p - me.p) + 5.0 * (to.v - me.v));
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
  Params known(const Unknown& d, const World& want) const
  {
    Unknown    all = d;
    const Unknown& base = design_->base();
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
    return feed_ * vectorOf(all);
  }

  /// Moves the guess on from one time to another, as the model and this very law would.
  void ahead(Guess& g, double from, double to) const
  {
    const int count = on_time_ ? std::clamp(static_cast<int>(std::ceil((to - from) / 0.0025 - 1e-6)), 0, 20) : 0;
    for (int k = 0; k < count; ++k) {
      const double   dt = (to - from) / count, t = from + k * dt;
      const Knot     want = this->wantedAt(t);
      const Gain     gain = design_->gainAt(t, gentle_);
      const Commands u = want.u - gain.x.cast<double>() * this->within(errorOf(g.x, want.x)) - gain.d.cast<double>() * this->known(g.d, want.x);
      g.x = design_->model().step(g.x, u, g.d, dt);
    }
  }

  Rotors rotors(int i, const Body& me, const Vec3& command, const Body& want) const
  {
    const Tilt   tilt = tiltOf(me.q, want.q);
    Vec3         torque = tilt.heading.conjugate() * Vec3(command[1], command[2], 0);
    const Vec3   nose = me.q * Vec3::UnitX(), up = me.q * Vec3::UnitZ();
    const double level = std::clamp((up.z() - 0.87) / 0.07, 0.0, 1.0);
    const double heading = -4.0 * level * std::atan2(nose.y(), nose.x()) - 4.0 * me.w.z();
    torque.z() = std::clamp(vehicle_.uav_inertia.z() * heading, -0.1, 0.1);
    return allocate(vehicle_, std::max(command[0], least_) / strength_[i], torque / strength_[i]);
  }

  std::shared_ptr<const Designs>    designs_;
  const Design*                     design_{nullptr};
  Vehicle                           vehicle_{};
  Loss                              loss_;
  double                            lost_at_{1e9}, over_{knob("over", 0.3)}, over_hangs_{knob("over_hangs", 0.5)};  ///< s
  double                            reach_{knob("reach", 0.3)}, reach_v_{knob("reach_v", 2.5)};  ///< m, m/s
  Vec3                              shift_{Vec3::Zero()}, shift_v_{Vec3::Zero()};
  Error                             jump_{Error::Zero()};  ///< of the motion, when it was found
  double                            tilt_most_{knob("tilt_most", 78.0) / 57.3}, turn_most_{knob("turn_most", 60.0) / 57.3};  ///< from upright, and from the plan
  double                            load_p_most_{knob("load_p_most", 1.0)}, load_v_most_{knob("load_v_most", 4.0)};  ///< m, m/s
  double                            load_turn_most_{knob("load_turn_most", 1.0)}, load_rate_most_{knob("load_rate_most", 6.0)};  ///< rad, rad/s
  double                            back_{knob("back", 0.15)};  ///< s
  std::array<double, 4>             slack_{-1e9, -1e9, -1e9, -1e9};
  double                            near_{knob("near", 0.85)}, near_push_{knob("near_push", 3.0)};  ///< m; how strongly
  double                            apart_{knob("apart", 1.2)};  ///< m
  double                            gentle_{0}, strange_from_{knob("strange_from", 3.0)}, strange_to_{knob("strange_to", 10.0)};  ///< N
  double                            feed_{knob("feed", 1.0)}, own_{knob("own", 1.0)};  ///< switches, to see what a part is worth
  bool                              on_time_{knob("ahead", 1.0) > 0};
  std::array<double, 4>             strength_{1, 1, 1, 1};
  std::array<Eigen::Quaterniond, 4> own_q_;
  double                            start_{0}, least_{knob("least", 8.0)};  ///< s, N
  Guess                             guess_{};
  Thrusts                           told_{};
};

}  // namespace slung_load::lab::whole
