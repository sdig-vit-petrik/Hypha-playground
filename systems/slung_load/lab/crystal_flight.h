#pragma once

/// @file
/// Shaper: a flight law whose formation is not in the plan but in the state of an optimiser (crystal.h). The plan says where the load goes; what each cable pulls
/// is the plan's pull, moved so that all together carry what the load is felt to need, plus a change among the six free directions that J asks for.
///
///   50 times a second    felt: mass, wind, pushes from the estimator, smoothed; how much they vary, from what the smoothing leaves
///                        shape: one step of Newton (or of a gradient flow, or each aircraft for its own cable) on J
///   20 times a second    each aircraft gets the path of its hook for 1.5 s ahead: what the changes of the pulls, filtered so that a rotor can follow, mean in metres
///   500 times a second   the tracker of main (UavController)

#include "../test/flight.h"
#include "crystal.h"
#include "crystal_chain.h"
#include "crystal_lean.h"
#include <chrono>
#include "law.h"

#include <cstring>
#include <numbers>
#include <deque>
#include <future>
#include <string>

namespace slung_load::lab::crystal {

inline double knob(const char* name, double otherwise)
{
  const char* value = std::getenv((std::string("CRYSTAL_") + name).c_str());
  return value == nullptr ? otherwise : std::atof(value);
}

enum class How { hold, keep, newton, flow, own, copy, chain };

inline How howOf(const std::string& name)
{
  return name == "hold" ? How::hold : name == "keep" ? How::keep : name == "flow" ? How::flow : name == "own" ? How::own : name == "copy" ? How::copy : name == "chain" ? How::chain : How::newton;
}

class Shaper : public Law
{
public:
  using Four = Crystal<4>;
  using Pulls = Four::Pulls;

  explicit Shaper(How how) : how_(how) {}

  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    v_ = vehicle, plan_ = plan, start_ = start, k_ = 0;
    Machine<4> m;
    for (int i = 0; i < 4; ++i) {
      m.hooks[i] = vehicle.load_hooks[i];
    }
    m.gyration = vehicle.load_inertia / vehicle.load_mass;
    m.uav_mass = vehicle.uav_mass, m.gravity = vehicle.gravity, m.length = vehicle.cable_length;
    m.above = std::sin(knob("above", 12.0) * std::numbers::pi / 180);  // 5 degrees are the limit; the load sways
    Dials d;
    d.price = knob("price", 1.0), d.barrier = knob("barrier", 0.3), d.sigmas = knob("sigmas", 3.0), d.edge = knob("edge", 0.03);
    crystal_.emplace(m, d);
    controllers_.assign(4, UavController(vehicle, test::kGains));
    if (how_ == How::hold) {
      for (int i = 0; i < 4; ++i) {
        controllers_[i].follow(ownPath(vehicle, plan, start, i));
      }
    }
    shape_.setZero();
    for (auto& s : filter_) {
      s.setZero();
    }
    lengths_.fill(vehicle.cable_length), give_ = 1 / vehicle.cable_stiffness;
    mass_ = vehicle.load_mass, slow_.setZero(), wind_.setZero(), push_.setZero(), wind_slow_.setZero(), push_slow_.setZero(), vary_.setZero();
    last_look_ = {};
    lost_ = -1, three_.reset(), broken_.fill(0);
    // where the load is about level: 1. Around the loop three cables carry it as they can, each on its part of the plan: 0. A second and a half on the way between.
    const int           knots = static_cast<int>(std::lround(plan.duration() / 0.05)) + 1;
    std::vector<double> level(knots), least(knots);
    for (int k = 0; k < knots; ++k) {
      const double up = (attitude(plan.state(0.05 * k)) * Vec3::UnitZ()).z();
      level[k] = std::clamp((up - std::cos(knob("steep", 35.0) / 57.3)) / 0.06, 0.0, 1.0);
    }
    calm_.assign(knots, 0.0);
    for (int k = 0; k < knots; ++k) {
      least[k] = 1;
      for (int j = std::max(0, k - 10); j <= std::min(knots - 1, k + 10); ++j) {
        least[k] = std::min(least[k], level[j]);
      }
    }
    for (int k = 0; k < knots; ++k) {
      double sum = 0;
      for (int j = -10; j <= 10; ++j) {
        const double w = 0.5 * (1 + std::cos(std::numbers::pi * j / 11.0)) / 11.0;
        sum += w * least[std::clamp(k + j, 0, knots - 1)];
      }
      calm_[k] = sum;
    }
  }

  Thrusts step(const Sight& sight) override
  {
    if (how_ != How::hold) {
      const double t = sight.time - start_;
      if (how_ == How::chain && lost_ < 0) {
        this->ponder(t);
      }
      if (k_ % 20 == 0) {
        this->feel(sight);
        if (t > 0 && lost_ < 0 && knob_loss_ > 0) {
          this->watch(sight, t);
        }
        if (t > -0.1) {
          lost_ < 0 ? (how_ == How::own ? this->formOwn(sight, t) : how_ == How::copy ? this->formCopies(t) : this->form(t)) : this->formThree(t);
        }
      }
      if (k_ % 50 == 0) {
        lost_ < 0 ? this->send(sight.time) : this->sendThree(sight.time);
      }
    }
    if (k_++ % 2 == 0) {
      for (int i = 0; i < 4; ++i) {
        const Aircraft& a = sight.own[i];
        last_[i] = controllers_[i].step(sight.time, a.state, a.tension || !sight.learnt || how_ == How::hold ? a.tension : std::optional(sight.learnt->tension[i]), a.felt).value_or(last_[i]);
      }
    }
    return last_;
  }

  /// The pulls on the load that are being flown to, world.
  Pulls wanted(double t) const { return this->base(plan_->state(t)) + shape_; }
  const Four::Look& last() const { return last_look_; }
  double curve() const { return curve_; }
  const Mat3& vary() const { return vary_; }
  Vec3 felt() const { return slow_; }
  double massFelt() const { return mass_; }

protected:
  Pulls base(const State& x) const
  {
    Pulls f;
    for (int i = 0; i < 4; ++i) {
      f.col(i) = -x[at::tension(i)] * part(x, at::cable(i));
    }
    return f;
  }

  /// What the load needs beyond the plan: other weight, wind, pushes. World, N; and what of it changes faster than the formation follows.
  void feel(const Sight& s)
  {
    const Vec3 push = s.learnt ? s.learnt->push : Vec3(Vec3::Zero());
    const State  x = plan_->state(s.time - start_);
    const Vec3   blows = this->blowsAt(x, s.outside.wind, push);
    const double dt = 0.02;
    wind_ += dt / knob_fast_ * (s.outside.wind - wind_), push_ += dt / knob_push_ * (push - push_);
    wind_slow_ += dt / knob_slow_ * (s.outside.wind - wind_slow_), push_slow_ += dt / knob_slow_ * (push - push_slow_);
    slow_ = this->blowsAt(x, wind_slow_, push_slow_);
    mass_ += dt / knob_fast_ * (s.outside.load_mass - mass_);
    const Vec3 rest = blows - slow_;
    vary_ += dt / knob_vary_ * (rest * rest.transpose() - vary_);
    if (s.learnt) {
      for (int i = 0; i < 4; ++i) {
        lengths_[i] += dt / 1.0 * (s.learnt->length[i] - lengths_[i]);
      }
      give_ += dt / 1.0 * (s.learnt->give - give_);
      // the tracker learns what pushes its aircraft, but no more than 8 N on an axis; what is beyond (rotors in a strong wind) it is sent aside for, as far as that force moves it
      for (int i = 0; i < 4; ++i) {
        const Vec3 p = s.learnt->uav_push[i] + v_->drag(v_->uav_area, s.learnt->uavs[i].velocity, s.outside.wind);
        beyond_[i] += dt / 0.3 * (knob_beyond_ * (p.cwiseMax(-8.0).cwiseMin(8.0) - p) / (v_->uav_mass * test::kGains.position) - beyond_[i]);
      }
    }
  }

  /// What acts on the load at a knot of the plan, that the plan has not: wind and pushes, world.
  Vec3 blowsAt(const State& x, const Vec3& wind, const Vec3& push) const
  {
    const Vec3 v = part(x, at::velocity);
    return v_->drag(v_->load_area, v, wind) - v_->drag(v_->load_area, v, Vec3::Zero()) + push;
  }

  /// What the pulls must add up to there. The plan's carry its weight, drag and acceleration already: that, times the mass, less what blows.
  Vec3 needAt(const State& x, const Vec3& blows) const
  {
    Vec3 all = Vec3::Zero();
    for (int i = 0; i < 4; ++i) {
      all -= x[at::tension(i)] * part(x, at::cable(i));
    }
    all *= mass_ / v_->load_mass;
    // cables do not push, and more than this no formation can lean against
    const double weight = mass_ * v_->gravity;
    Vec3         out = blows;
    out.z() = std::clamp(out.z(), -4.0 * weight, 0.4 * weight);
    out.head<2>() *= std::min(1.0, 0.8 * weight / std::max(out.head<2>().norm(), 1e-9));
    return all - out;
  }

  Mat3 unknown() const
  {
    // what may come although nobody has felt it yet, what has varied, and a part of what is felt: a strong wind is seldom a steady one
    const double side = v_->drag(v_->load_area, Vec3::Zero(), Vec3(knob_wind_, 0, 0)).norm(), weight = mass_ * v_->gravity;
    Mat3         u = Vec3(side * side / 2, side * side / 2, knob_heave_ * knob_heave_ + 0.03 * 0.03 * weight * weight).asDiagonal();
    u += vary_ + knob_part_ * knob_part_ * (slow_ * slow_.transpose() + Mat3::Identity() * slow_.head<2>().squaredNorm()) / 2;
    return u;
  }

  /// J and its slope over what comes: the plan's knots for `ahead_` s, with the same change of the pulls in the frame of the load.
  Need needOf(const State& x, const Eigen::Quaterniond& back) const
  {
    Need n;
    n.force = back * this->needAt(x, this->blowsAt(x, wind_slow_, push_slow_));
    n.unknown = back.toRotationMatrix() * this->unknown() * back.toRotationMatrix().transpose();
    n.up = back * Vec3::UnitZ();
    const Outside still = v_->still();
    for (int i = 0; i < 4; ++i) {
      const auto hook = hookOf(*v_, x, i, still);
      n.on_uav[i] = back * (v_->drag(v_->uav_area, hook.velocity, wind_) - v_->uav_mass * hook.acceleration);
    }
    return n;
  }

  void form(double t)
  {
    if (how_ == How::keep || how_ == How::chain) {
      return;
    }
    // the shape lives in the frame of the load; at rest there is one knot to look at
    const bool rests = t > plan_->duration() - 0.01 || plan_->duration() <= 2.01;
    const int  count = rests ? 1 : ahead_;
    struct At
    {
      Need  need;
      Pulls base;
    };
    std::array<At, 12> look;
    for (int j = 0; j < count; ++j) {
      const State              x = plan_->state(t + (count == 1 ? 0.0 : 0.15 * j));
      const Eigen::Quaterniond back = attitude(x).conjugate();
      look[j].need = this->needOf(x, back);
      look[j].base = this->carried(x, back, look[j].need.force);
    }
    using Free = Four::Free;
    using Curve = Four::Curve;
    const auto& Z = crystal_->null();
    const auto  slope = [&](const Pulls& shape, Free& g) {
      double value = 0;
      g.setZero();
      for (int j = 0; j < count; ++j) {
        Pulls       s;
        const Pulls f = look[j].base + shape;
        const auto  o = crystal_->look(f, look[j].need, &s);
        value += o.value / count;
        if (o.stands) {
          g += Z.transpose() * s.reshaped() / count;
        }
        if (j == 0) {
          last_look_ = o;
        }
      }
      return value;
    };
    Free         g;
    const double here = slope(shape_, g);
    if (!std::isfinite(here)) {  // the plan's own shape does not stand under this need: go back towards it
      shape_ *= 0.98;
      return;
    }
    // for a look at the transitions: at one moment it searches for a better formation from many starts and goes there straight, whatever lies between
    if (knob_hop_ > 0 && t >= knob_hop_ && !hopped_) {
      hopped_ = true;
      Random random(11);
      double best = here;
      for (int n = 0; n < 200; ++n) {
        Pulls f = crystal_->cone(random.uniform(0.2, 1.3), look[0].need.force);
        for (double& v : f.reshaped()) {
          v += random.normal() * 0.25 * look[0].need.force.z() * random.uniform(0.0, 1.0);
        }
        f = crystal_->balance(f, look[0].need.force);
        const auto s = crystal_->settle(f, look[0].need, 60, 0.1 * look[0].need.force.z());
        bool order = s.look.stands && s.look.margin > 0;
        for (int i = 0; i < 4 && order; ++i) {
          const Vec3& r = v_->load_hooks[i];
          order = f.col(i).head<2>().norm() < 0.05 * f.col(i).norm() || std::abs(std::remainder(std::atan2(f(1, i), f(0, i)) - std::atan2(r.y(), r.x()), 2 * M_PI)) < 1.5;
        }
        if (order && s.look.value < best - 0.5) {
          best = s.look.value, hop_to_ = f - look[0].base, hopping_ = true;
        }
      }
      if (knob_tell_ > 0) {
        std::fprintf(stderr, "hop at %.1f: J %.1f, best found %.1f\n", t, here, best);
      }
    }
    if (hopping_) {
      const Pulls way = hop_to_ - shape_;
      const double far = way.norm(), most = knob_most_ * 0.02;
      shape_ += std::min(1.0, most / std::max(far, 1e-9)) * way;
      hopping_ = far > 0.3;
      return;
    }
    Free step;
    if (how_ == How::newton || how_ == How::copy) {
      Curve h;
      Free  beside;
      const auto look_here = last_look_;
      for (int k = 0; k < Four::kFree; ++k) {
        Pulls s = shape_;
        s.reshaped() += 1e-4 * Z.col(k);
        slope(s, beside);
        h.col(k) = (beside - g) / 1e-4;
      }
      last_look_ = look_here;
      const Eigen::SelfAdjointEigenSolver<Curve> eigen(0.5 * (h + h.transpose()));
      curve_ = eigen.eigenvalues()[0];
      step = -eigen.eigenvectors() * ((eigen.eigenvectors().transpose() * g).array() / eigen.eigenvalues().array().abs().max(0.05)).matrix();
      step *= 0.02 / knob_pace_;
    } else {
      step = -knob_rate_ * 0.02 * g;
    }
    const double most = knob_most_ * 0.02, size = step.norm();
    step *= size > most ? most / size : 1.0;
    // never uphill
    for (int tries = 0; tries < 4; ++tries, step *= 0.3) {
      Pulls next = shape_;
      next.reshaped() += Z * step;
      double value = 0;
      for (int j = 0; j < count; ++j) {
        value += crystal_->look(look[j].base + next, look[j].need).value / count;
      }
      if (value <= here + 1e-9) {
        shape_ = next;
        break;
      }
    }
  }

  /// The plan's pulls in the frame of the load, changed by as little as carries the need. The torque that turns the load stays.
  Pulls carried(const State& x, const Eigen::Quaterniond& back, const Vec3& need) const
  {
    // another mass scales all pulls: the cables keep their directions, and the aircraft their paths
    const Pulls f = (knob_scale_ > 0 ? mass_ / v_->load_mass : 1.0) * back.toRotationMatrix() * this->base(x);
    return crystal_->more(f, need - f.rowwise().sum());
  }

  /// The pulls at a time of the plan, for a change of shape s and blows b.
  Pulls pullsAt(const State& x, const Pulls& shape, const Vec3& blows) const
  {
    const Eigen::Quaterniond turn = attitude(x), back = turn.conjugate();
    const Pulls              f = this->carried(x, back, back * this->needAt(x, blows)) + shape;
    return turn.toRotationMatrix() * f;
  }

  /// The other way without a leader: each aircraft works out the whole formation from its own opinion of mass and wind, and flies its own place in it. Nothing is said
  /// between them but what the filter hears anyway. Column i of shape_ is that of copy i.
  void formCopies(double t)
  {
    const double mass = mass_;
    const Vec3   wind = wind_slow_, push = push_slow_;
    Pulls        all;
    for (int i = 0; i < 4; ++i) {
      shape_ = copies_[i];
      mass_ = mass * (1 + 0.5 * (opinion_[i] - 1)), wind_slow_ = opinion_[i] * wind, push_slow_ = opinion_[i] * push;
      this->form(t);
      copies_[i] = shape_;
      all.col(i) = shape_.col(i);
    }
    mass_ = mass, wind_slow_ = wind, push_slow_ = push;
    shape_ = all;
  }
  std::array<Pulls, 4> copies_{Pulls::Zero(), Pulls::Zero(), Pulls::Zero(), Pulls::Zero()};

  /// Each aircraft by itself: it sees where the others are, works out from that and from the balance what each cable pulls, and moves its own pull down J: a step of its
  /// own three slopes and curvatures, and what the balance lacks. Nobody says what the formation is to be. Column i of shape_ is known to aircraft i alone.
  void formOwn(const Sight& s, double t)
  {
    if (!s.learnt) {
      return;
    }
    const State              x = plan_->state(t);
    const Eigen::Quaterniond back = attitude(x).conjugate(), turn = attitude(s.formation).normalized();
    const auto&              m = crystal_->machine();
    Pulls                    next = shape_;
    for (int i = 0; i < 4; ++i) {
      const double mass = mass_, part_of_wind = opinion_[i];
      mass_ *= 1 + 0.5 * (opinion_[i] - 1);          // its own opinion of the mass and the wind
      Need n = this->needOf(x, back);
      const Vec3 blows = part_of_wind * this->blowsAt(x, wind_slow_, push_slow_);
      n.force = back * this->needAt(x, blows);
      const Pulls plan = this->carried(x, back, n.force);
      mass_ = mass;
      Eigen::Matrix<double, 6, 4> E;
      for (int j = 0; j < 4; ++j) {
        const UavState& u = s.heard[j].state;
        const Vec3      d = turn.conjugate() * (u.position + u.attitude * v_->uav_hook - part(s.formation, at::position)) - m.hooks[j];
        E.col(j) << d.normalized(), 3 * m.hooks[j].cross(d.normalized());
      }
      Vec6 wants = Vec6::Zero();
      wants.head<3>() = n.force;
      const Eigen::Vector4d T = E.colPivHouseholderQr().solve(wants);
      Pulls mine;
      for (int j = 0; j < 4; ++j) {
        mine.col(j) = std::max(T[j], 0.5) * E.block<3, 1>(0, j);
      }
      const Vec3 told = plan.col(i) + shape_.col(i);
      mine.col(i) = told;
      mine = crystal_->balance(mine, n.force);
      Pulls      g, other;
      const auto o = crystal_->look(mine, n, &g);
      if (!o.stands) {
        continue;
      }
      last_look_ = o;
      Mat3 h;
      for (int d = 0; d < 3; ++d) {
        Pulls beside = mine;
        beside(d, i) += 1e-4;
        crystal_->look(beside, n, &other);
        h.col(d) = (other.col(i) - g.col(i)) / 1e-4;
      }
      const Eigen::SelfAdjointEigenSolver<Mat3> eigen(0.5 * (h + h.transpose()));
      Vec3 step = -0.02 * knob_pull_ * eigen.eigenvectors() * (eigen.eigenvectors().transpose() * crystal_->inner(g).col(i)).cwiseQuotient(eigen.eigenvalues().cwiseAbs().cwiseMax(0.3));
      step *= std::min(1.0, 0.06 / std::max(step.norm(), 1e-9));
      next.col(i) += 0.02 * knob_share_ * (mine.col(i) - told) + step;
    }
    shape_ = next;
  }
  const double knob_pull_{knob("pull", 0.3)}, knob_share_{knob("share", 0.3)};  ///< 1/s; the others are seen where they were some half a second ago
  std::array<double, 4> opinion_{1 + knob("differ", 0.0), 1 - 0.7 * knob("differ", 0.0), 1 + 0.4 * knob("differ", 0.0), 1 - knob("differ", 0.0)};

  /// The flight as it would be without changes, for the mass and wind that are known, ready to be thought over.
  Chain chainNow() const
  {
    Machine<4> m = crystal_->machine();
    m.above = 0.0872, m.upright = std::cos(knob_tilt_ / 57.29578), m.thrust_min = 12;
    Chain chain(m, crystal_->dials);
    chain.haste = knob_haste_;
    std::vector<ChainKnot> knots(std::lround(plan_->duration() / 0.05) + 33);
    for (size_t k = 0; k < knots.size(); ++k) {
      const State              x = plan_->state(0.05 * static_cast<double>(k));
      const Eigen::Quaterniond back = attitude(x).conjugate();
      auto&                    q = knots[k];
      q.load = part(x, at::position), q.turn = attitude(x).toRotationMatrix();
      q.need = this->needOf(x, back);
      q.base = this->carried(x, back, q.need.force);
      for (int i = 0; i < 4; ++i) {
        q.hooks.col(i) = hookOf(*v_, x, i, v_->still()).position;
      }
    }
    chain.start(std::move(knots));
    return chain;
  }

  /// The whole flight anew, for the mass and the wind that are known by now: once before the start, then every second and a half, beside the loop of 1 kHz on a thread of its
  /// own. What it finds holds from `kLate` after it began, wherever it was done sooner; until then the changes stay as they are.
  void ponder(double t)
  {
    constexpr double kLate = 1.0;
    if (chain_ready_ && t >= *chain_ready_ - 1e-9) {
      auto [chain, better, ms] = thinking_.get();
      chain_ready_.reset();
      chain_ms_ = std::max(chain_ms_, ms), ++chain_count_;
      if (knob_tell_ > 0) {
        std::fprintf(stderr, "chain at %.2f: J %.1f -> %.1f W in %d rounds, %.0f ms, mass %.2f wind %.1f\n", t, chain.before, chain.after, chain.rounds, ms, mass_, wind_slow_.norm());
        for (size_t k : {size_t{0}, chain.knots.size() / 2, chain.knots.size() - 1}) {
          Pulls f = chain.knots[k].base;
          f.reshaped() += crystal_->null() * chain.changeAt(static_cast<double>(k));
          const auto o = chain.crystal.look(f, chain.knots[k].need), was = chain.crystal.look(chain.knots[k].base, chain.knots[k].need);
          std::fprintf(stderr, "   knot %zu: J %.0f (%.0f) margin %.3f (%.3f) cones %.0f %.0f %.0f %.0f  T %.1f %.1f %.1f %.1f sigma %.1f\n", k, o.value, was.value, o.margin, was.margin, cones<4>(f)[0], cones<4>(f)[1], cones<4>(f)[2], cones<4>(f)[3], o.tension[0], o.tension[1], o.tension[2], o.tension[3], o.sigma.maxCoeff());
        }
      }
      if (better) {
        chained_.emplace(std::move(chain));
      }
    }
    const bool first = k_ == 150, again = knob_again_ > 0 && t > 0.5 && t + kLate + 1.0 < plan_->duration() && k_ % static_cast<long>(1000 * knob_again_) == 0;
    if (chain_ready_ || !(first || again)) {
      return;
    }
    Chain chain = this->chainNow();
    if (!first) {
      if (chained_) {
        chain.c = chained_->c;
      }
      chain.held = std::max(3, static_cast<int>((t + kLate) / 0.05 / Chain::kSpan) + 4);
    }
    thinking_ = std::async(std::launch::async, [chain = std::move(chain), rounds = first ? 25 : 10]() mutable {
      const auto begun = std::chrono::steady_clock::now();
      const bool better = chain.solve(rounds);
      return std::tuple(std::move(chain), better, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begun).count());
    });
    chain_ready_ = first ? 0.0 : t + kLate;
  }

  /// Hands the paths out. The changes go through three equal lags, so that place, speed and acceleration of each hook go on smoothly.
  void send(double now)
  {
    constexpr double kStep = 0.05;
    const int        knots = 30;
    const long       n = std::lround((now - start_) / kStep);
    // the filter's states are those at the knot before `now`
    std::array<Eigen::Matrix<double, 18, 1>, 3> s = filter_;
    Eigen::Matrix<double, 18, 1>                aim;
    aim << shape_.reshaped(), wind_, push_;
    if (k_ == 0) {
      s.fill(aim), filter_ = s;
    }
    const double keep = std::exp(-kStep / knob_lag_);
    const auto   on = [&](auto& q) {
      q[0] = aim + keep * (q[0] - aim);
      q[1] = q[0] + keep * (q[1] - q[0]);
      q[2] = q[1] + keep * (q[2] - q[1]);
    };
    std::array<HookTrajectory, 4> paths;
    for (int i = 0; i < 4; ++i) {
      paths[i] = {start_ + static_cast<double>(n) * kStep, kStep, {}};
      paths[i].knots.resize(knots + 1);
    }
    std::array<std::array<Vec3, 4>, 3> aside;  // of the hooks, from the plan's, at three knots in a row
    std::array<Pulls, 3>               pulls;
    const Outside                      still = v_->still();
    const auto                         at = [&](long j, int slot) {
      const State x = plan_->state(static_cast<double>(n + j) * kStep);
      Pulls       shape = s[2].head<12>().reshaped(3, 4);
      if (chained_) {
        shape.reshaped() += crystal_->null() * chained_->changeAt(static_cast<double>(n + j));
      }
      const Pulls was = this->base(x), f = this->pullsAt(x, shape, this->blowsAt(x, s[2].segment<3>(12), s[2].tail<3>()));
      pulls[slot] = f;
      for (int i = 0; i < 4; ++i) {
        const double T = f.col(i).norm(), T0 = was.col(i).norm();
        // the tracker adds the stretch of the file: here is what the cable is longer than that
        aside[slot][i] = (lengths_[i] + (give_ - 1 / v_->cable_stiffness) * T) * f.col(i) / T - v_->cable_length * was.col(i) / T0;
      }
    };
    at(-1, 0), on(s);
    if (k_ > 0) {
      filter_ = s;
    }
    at(0, 1);
    for (int j = 0; j <= knots; ++j) {
      on(s);
      at(j + 1, 2);
      const State x = plan_->state(static_cast<double>(n + j) * kStep);
      for (int i = 0; i < 4; ++i) {
        auto knot = hookOf(*v_, x, i, still);
        knot.position += aside[1][i] + beyond_[i];
        knot.velocity += (aside[2][i] - aside[0][i]) / (2 * kStep);
        knot.acceleration += (aside[2][i] - 2 * aside[1][i] + aside[0][i]) / (kStep * kStep);
        knot.pull = -pulls[1].col(i);
        paths[i].knots[j] = knot;
      }
      aside[0] = aside[1], aside[1] = aside[2];
      pulls[0] = pulls[1], pulls[1] = pulls[2];
    }
    for (int i = 0; i < 4; ++i) {
      controllers_[i].follow(paths[i]);
    }
  }

public:
  double chain_ms_{0};      ///< the longest
  int    chain_count_{0};

protected:
  std::optional<Chain>  chained_;
  std::optional<double> chain_ready_;
  std::future<std::tuple<Chain, bool, double>> thinking_;
  const double knob_again_{knob("again", 1.5)}, knob_tilt_{knob("tilt", 76.5)}, knob_haste_{knob("haste", 0.03)}, knob_tell_{knob("tell", 0)};

  // ---- three cables

  using Three = Crystal<3>;
  using Pulls3 = Three::Pulls;
  using Lag3 = Eigen::Matrix<double, 17, 1>;  ///< pulls beyond the balance (9), lean (2), wind, push

  Pulls3 rest(const Pulls& f) const
  {
    Pulls3 out;
    for (int i = 0, j = 0; i < 4; ++i) {
      if (i != lost_) {
        out.col(j++) = f.col(i);
      }
    }
    return out;
  }

  /// A cable that is longer than it can be and pulls nothing is no cable any more. One that is only slack is shorter.
  void watch(const Sight& s, double t)
  {
    if (!s.learnt) {
      return;
    }
    const Eigen::Quaterniond turn = attitude(s.formation).normalized();
    for (int i = 0; i < 4; ++i) {
      const UavState& u = s.learnt->uavs[i];
      const double    far = (u.position + u.attitude * v_->uav_hook - part(s.formation, at::position) - turn * v_->load_hooks[i]).norm();
      const bool      pulls = s.heard[i].tension.value_or(s.learnt->tension[i]) > 0.8;
      broken_[i] = !pulls && far > s.learnt->length[i] + knob_loss_ ? broken_[i] + 1 : 0;
      if (broken_[i] >= 5) {
        this->lose(i, t);
        return;
      }
    }
  }

  void lose(int i, double t)
  {
    std::array<Pulls3, 3> had;
    const long            n = std::lround(t / 0.05) - 1;  // the knot that the filter is at
    const State           x = plan_->state(static_cast<double>(n) * 0.05);
    const Mat3            back = attitude(x).conjugate().toRotationMatrix();
    lost_ = i;
    three_.emplace(without(crystal_->machine(), i), crystal_->dials);
    for (int j = 0; j < 3; ++j) {
      had[j] = back * this->rest(this->pullsAt(x, Pulls(filter_[j].head<12>().reshaped(3, 4)), this->blowsAt(x, filter_[j].segment<3>(12), filter_[j].tail<3>())));
      lag3_[j].tail<6>() = filter_[j].tail<6>(), lag3_[j].segment<2>(9).setZero();
      lag3_[j].head<9>() = (had[j] - this->balanced3(x, Eigen::Vector2d(0, 0), this->blowsAt(x, filter_[j].segment<3>(12), filter_[j].tail<3>()))).reshaped();
    }
    three_->lean.setZero();
    three_->f = this->balanced3(x, three_->lean, this->blowsAt(x, wind_, push_));
    aim3_.setZero();
    // the one without a cable flies on along its own part of the plan, where nobody else will be, and out by a metre once the load is level
    HookTrajectory alone{start_ + t, 0.05, {}};
    const int      count = std::max(80, static_cast<int>(std::ceil((plan_->duration() - t) / 0.05)) + 60);
    const auto     beside = [&](double at) {
      const State x = plan_->state(at);
      const Vec3  hook = hookOf(*v_, x, i, v_->still()).position, out = (hook - part(x, at::position)).normalized();
      const double s = std::clamp((at - t) / 2.5, 0.0, 1.0);
      return Vec3(s * s * s * (10 - 15 * s + 6 * s * s) * this->calmAt(at) * (out + Vec3(0, 0, 0.5)));
    };
    for (int k = 0; k <= count; ++k) {
      const double at = t + 0.05 * k;
      auto         knot = hookOf(*v_, plan_->state(at), i, v_->still());
      const Vec3   a = beside(at - 0.05), b = beside(at), c = beside(at + 0.05);
      knot.position += b, knot.velocity += (c - a) / 0.1, knot.acceleration += (c - 2 * b + a) / 0.0025;
      knot.pull.setZero();
      alone.knots.push_back(knot);
    }
    controllers_[i].follow(alone);
  }

  double calmAt(double t) const
  {
    const double at = std::clamp(t / 0.05, 0.0, static_cast<double>(calm_.size() - 1));
    const size_t k = std::min(static_cast<size_t>(at), calm_.size() - 1), next = std::min(k + 1, calm_.size() - 1);
    return calm_[k] + (at - static_cast<double>(k)) * (calm_[next] - calm_[k]);
  }

  /// The plan's pulls of the three, changed by as little as carries the need and keeps the plan's torque, for a load that leans; its frame.
  Pulls3 balanced3(const State& x, const Eigen::Vector2d& lean, const Vec3& blows) const
  {
    const Mat3 back = Leaning<3>::turnOf(lean).transpose() * attitude(x).conjugate().toRotationMatrix();
    const Vec3 torque = crystal_->torqueOf(attitude(x).conjugate().toRotationMatrix() * this->base(x));
    return three_->crystal.balance(mass_ / v_->load_mass * back * this->rest(this->base(x)), back * this->needAt(x, blows), torque);
  }

  void formThree(double t)
  {
    const bool rests = t > plan_->duration() - 0.01 || plan_->duration() <= 2.01;
    if (how_ == How::keep || this->calmAt(t) < 0.99 || (!rests && knob_three_ <= 0)) {
      return;
    }
    const State x = plan_->state(t);
    Need        n = this->needOf(x, attitude(x).conjugate());
    for (int i = lost_; i < 3; ++i) {
      n.on_uav[i] = n.on_uav[i + 1];
    }
    three_->step(n, 1.0, 2 * knob_most_ * 0.02);
    const Pulls3 base = this->balanced3(x, three_->lean, this->blowsAt(x, wind_slow_, push_slow_));
    aim3_ = three_->crystal.inner(three_->f - base);
  }

  void sendThree(double now)
  {
    constexpr double kStep = 0.05;
    const int        knots = 30;
    const long       n = std::lround((now - start_) / kStep);
    auto             s = lag3_;
    Lag3             aim;
    aim << aim3_.reshaped(), three_->lean, wind_, push_;
    const double keep = std::exp(-kStep / knob_lag3_);
    const auto   on = [&](auto& q) {
      q[0] = aim + keep * (q[0] - aim), q[1] = q[0] + keep * (q[1] - q[0]), q[2] = q[1] + keep * (q[2] - q[1]);
    };
    std::array<Pulls3, 3> place, pulls;
    std::array<int, 3>    who{};
    for (int i = 0, j = 0; i < 4; ++i) {
      if (i != lost_) {
        who[j++] = i;
      }
    }
    const auto at = [&](long j, int slot) {
      const State           x = plan_->state(static_cast<double>(n + j) * kStep);
      const double          calm = this->calmAt(static_cast<double>(n + j) * kStep);
      const Eigen::Vector2d lean = calm * s[2].segment<2>(9);
      const Mat3            turn = attitude(x).toRotationMatrix() * Leaning<3>::turnOf(lean);
      Pulls                 shape = shape_;   // what all four would fly
      if (chained_) {
        shape.reshaped() += crystal_->null() * chained_->changeAt(static_cast<double>(n + j));
      }
      const Pulls3          f = (1 - calm) * this->rest(this->pullsAt(x, shape, this->blowsAt(x, s[2].segment<3>(11), s[2].tail<3>()))) + calm * turn * (this->balanced3(x, lean, this->blowsAt(x, s[2].segment<3>(11), s[2].tail<3>())) + Pulls3(s[2].head<9>().reshaped(3, 3)));
      pulls[slot] = f;
      for (int a = 0; a < 3; ++a) {
        const int    i = who[a];
        const double T = std::max(f.col(a).norm(), 1e-3);
        place[slot].col(a) = part(x, at::position) + turn * v_->load_hooks[i] + (lengths_[i] + (give_ - 1 / v_->cable_stiffness) * T) * f.col(a) / T;
      }
    };
    at(-1, 0), on(s);
    lag3_ = s;
    at(0, 1);
    std::array<HookTrajectory, 3> paths;
    for (auto& path : paths) {
      path = {start_ + static_cast<double>(n) * kStep, kStep, {}};
      path.knots.resize(knots + 1);
    }
    for (int j = 0; j <= knots; ++j) {
      on(s);
      at(j + 1, 2);
      for (int a = 0; a < 3; ++a) {
        paths[a].knots[j] = {place[1].col(a) + beyond_[who[a]], (place[2].col(a) - place[0].col(a)) / (2 * kStep), (place[2].col(a) - 2 * place[1].col(a) + place[0].col(a)) / (kStep * kStep), -pulls[1].col(a)};
      }
      place[0] = place[1], place[1] = place[2], pulls[0] = pulls[1], pulls[1] = pulls[2];
    }
    for (int a = 0; a < 3; ++a) {
      controllers_[who[a]].follow(paths[a]);
    }
  }

  int                       lost_{-1};
  std::array<int, 4>        broken_{};
  std::optional<Leaning<3>> three_;
  std::array<Lag3, 3>       lag3_;
  std::vector<double>       calm_;
  Pulls3                    aim3_;
  const double              knob_lag3_{knob("lag3", 0.3)};   ///< s: the step from four to three is a large one
  const double              knob_three_{knob("three", 0.0)};
  const double              knob_loss_{knob("loss", 0.03)};  ///< m, that a cable is longer than it can be; 0: nobody looks

  const double knob_hop_{knob("hop", 0.0)};
  bool         hopped_{false}, hopping_{false};
  Pulls        hop_to_;

  std::array<Vec3, 4> beyond_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};  ///< m
  const double        knob_beyond_{knob("beyond", 1.0)};
  How                                         how_;
  std::optional<Vehicle>                      v_;
  std::optional<Plan>                         plan_;
  std::optional<Four>                         crystal_;
  std::vector<UavController>                  controllers_;
  double                                      start_{0};
  long                                        k_{0};
  Thrusts                                     last_{};
  Pulls                                       shape_;                  ///< the change among the free directions, frame of the load
  std::array<Eigen::Matrix<double, 18, 1>, 3> filter_;                 ///< shape and force, thrice smoothed
  std::array<double, 4>                       lengths_{};
  double                                      give_{0}, mass_{0};
  Vec3                                        slow_, wind_, push_, wind_slow_, push_slow_;
  Mat3                                        vary_;
  Four::Look                                  last_look_;
  double                                      curve_{0};
  const double knob_scale_{knob("scale", 1.0)};
  const double knob_push_{knob("push", 1.0)};  ///< s: a push may be over soon, and to go after it does harm
  const double knob_fast_{knob("fast", 0.08)}, knob_slow_{knob("slow", 1.0)}, knob_vary_{knob("vary", 6.0)};  ///< s
  const double knob_wind_{knob("wind", 7.0)}, knob_heave_{knob("heave", 3.5)}, knob_part_{knob("part", 0.3)};     ///< m/s, N, -
  const double knob_pace_{knob("pace", 0.5)}, knob_most_{knob("most", 6.0)}, knob_rate_{knob("rate", 2.0)};      ///< s; N/s; N^2/J
  const double knob_lag_{knob("lag", 0.08)};                                                                       ///< s, of each of the three
  const int    ahead_{static_cast<int>(knob("ahead", 8))};
};

}  // namespace slung_load::lab::crystal
