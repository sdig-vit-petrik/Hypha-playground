#pragma once

/// @file
/// Design: from a plan of the load to a motion of the whole system that obeys the model (iterative LQR), and the time-varying gain about it.
/// All of it is made before the flight; in flight there is a lookup.
///
/// The gain acts on the error of the state and on what no file knows (Unknown): since that is constant, the backward pass sees what it
/// will do along the rest of the plan, and the gain answers before the error is there.

#include "riccati_model.h"

#include "slung_load/plan.h"
#include "slung_load/trajectory.h"

#include <Eigen/Cholesky>

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

namespace slung_load::lab::riccati {

/// A number that a tuning run may set from outside: RICCATI_name=value.
inline double knob(const char* name, double value)
{
  const char* text = std::getenv((std::string("RICCATI_") + name).c_str());
  return text ? std::atof(text) : value;
}

/// The size of an error that costs one. (Bryson's rule)
struct Weights
{
  double load_p = knob("load_p", 0.01), load_v = knob("load_v", 0.3), load_tilt = knob("load_tilt", 0.3), load_rate = knob("load_rate", 2.0);
  double uav_p = knob("uav_p", 0.15), uav_v = knob("uav_v", 0.6), uav_tilt = knob("uav_tilt", 0.3), uav_rate = knob("uav_rate", 3.0);
  double tension = knob("tension", 3.0);  // N, of a cable against the plan: a load is held by where the aircraft are, but how they share it must not drift
  double thrust = knob("thrust", 8.0), torque = knob("torque", 1.0);                // against the reference
  double thrust_slew = knob("thrust_slew", 4.0), torque_slew = knob("torque_slew", 0.7);  // a command against what the rotors give: how fast that changes, times the lag
};

struct Knot
{
  World    x;
  Commands u{Commands::Zero()};
};

/// What a gain is made for besides the state: what no file knows, and by how much more than planned each cable is wanted to pull.
inline constexpr int kD = kP + 4;
using Beside = Eigen::Matrix<double, kD, 1>;

struct Gain
{
  Eigen::Matrix<float, kU, kX> x;
  Eigen::Matrix<float, kU, kD> d;
};

/// What the four cables will pull under the gain, at some times ahead, less what they pull in the plan: linear in what is known now.
struct Outlook
{
  static constexpr int kTimes = 8;
  static constexpr int kApart = 24;  // steps of the design from one to the next: 0.12 s
  static constexpr int kRows = 4 * kTimes;
  Eigen::Matrix<float, kRows, kX> x;
  Eigen::Matrix<float, kRows, kD> d;
  Eigen::Matrix<float, kRows, 1>  planned;
};

class Design
{
public:
  static constexpr double kStep = 0.005;
  static constexpr double kSettle = 2.5;  // s
  static constexpr int    kInner = 3;  // steps of the model in one of the design

  /// @p stiffness: of the cables that it is made for, N/m
  Design(const Vehicle& vehicle, const Plan& plan, const Weights& weights = {}, int iterations = 4, double stiffness = kStiffness)
    : model_(vehicle), weights_(weights)
  {
    base_.soft = 1 / stiffness - 1 / kStiffness;
    this->wish(plan);
    knots_ = wanted_;
    gains_.resize(knots_.size());
    loop_.resize(knots_.size());
    ahead_.assign(knots_.size(), Commands::Zero());
    // from the wish, which no model obeys, to a motion that one does
    this->backward(false);
    for (int k = 0; k < iterations; ++k) {
      this->forward();
      last_pass_ = k + 1 == iterations;
      this->backward(k + 1 < iterations);
    }
    if (last_pass_ && knob("floor", 0) > 0) {
      this->foresee();
    }
    // a second gain about the same motion, for when less is certain
    last_pass_ = false;
    sharp_ = gains_;
    weights_.load_p = knob("gentle", 0.05);
    this->backward(false);
    gentle_ = std::move(gains_);
  }

  size_t      size() const { return knots_.size(); }
  const Knot& knot(size_t k) const { return knots_[k]; }
  const Knot& wanted(size_t k) const { return wanted_[k]; }
  const Gain& gain(size_t k) const { return sharp_[k]; }
  const Model& model() const { return model_; }
  const Unknown& base() const { return base_; }  ///< what it takes for granted

  /// The reference at any time: between two knots in proportion.
  Knot at(double time) const
  {
    const double place = std::clamp(time / kStep, 0.0, static_cast<double>(knots_.size() - 1));
    const size_t k = std::min(static_cast<size_t>(place + 1e-6), knots_.size() - 1);
    const double s = std::clamp(place - static_cast<double>(k), 0.0, 1.0);
    if (k + 1 >= knots_.size() || s < 1e-6) {
      return knots_[k];
    }
    return {moved(knots_[k].x, s * errorOf(knots_[k + 1].x, knots_[k].x)), knots_[k].u};
  }
  /// @p gentle: from 0, the one that holds the load as tightly as it can, to 1, the one that lets go before it does harm.
  Gain gainAt(double time, double gentle = 0) const
  {
    const auto k = static_cast<size_t>(std::lround(std::clamp(time / kStep, 0.0, static_cast<double>(knots_.size() - 1))));
    const auto g = static_cast<float>(gentle);
    return {(1 - g) * sharp_[k].x + g * gentle_[k].x, (1 - g) * sharp_[k].d + g * gentle_[k].d};
  }

  struct Slopes
  {
    Eigen::Matrix<double, kX, kX> x;
    Eigen::Matrix<double, kX, kU> u;
    Eigen::Matrix<double, kX, kP> d;
    Eigen::Matrix<double, 4, kX>  pull_x;  ///< of the four tensions
    Eigen::Matrix<double, 4, kP>  pull_d;
  };
  Eigen::Vector4d tensions(const World& x, const Unknown& d) const
  {
    Eigen::Vector4d t;
    for (int i = 0; i < 4; ++i) {
      t[i] = model_.pull(x.load, x.uav[i], i, d, false).tension;
    }
    return t;
  }
  Slopes slopes(const Knot& at) const
  {
    Slopes           s;
    constexpr double e = 1e-5;
    const World      after = model_.step(at.x, at.u, base_, kStep, kInner, false);
    const auto       go = [&](const World& x, const Commands& u, const Unknown& d) { return errorOf(model_.step(x, u, d, kStep, kInner, false), after); };
    s.pull_x.setZero(), s.pull_d.setZero();
    for (int j = 0; j < kX; ++j) {
      s.x.col(j) = (go(moved(at.x, e * Error::Unit(j)), at.u, base_) - go(moved(at.x, -e * Error::Unit(j)), at.u, base_)) / (2 * e);
      s.pull_x.col(j) = (this->tensions(moved(at.x, e * Error::Unit(j)), base_) - this->tensions(moved(at.x, -e * Error::Unit(j)), base_)) / (2 * e);
    }
    for (int j = 0; j < kU; ++j) {
      s.u.col(j) = (go(at.x, at.u + e * Commands::Unit(j), base_) - go(at.x, at.u - e * Commands::Unit(j), base_)) / (2 * e);
    }
    for (int j = 0; j < kP; ++j) {
      const double g = j == 7 ? 1e-7 : 1e-5;
      s.d.col(j) = (go(at.x, at.u, unknownOf(vectorOf(base_) + g * Params::Unit(j))) - go(at.x, at.u, unknownOf(vectorOf(base_) - g * Params::Unit(j)))) / (2 * g);
      s.pull_d.col(j) = (this->tensions(at.x, unknownOf(vectorOf(base_) + g * Params::Unit(j))) - this->tensions(at.x, unknownOf(vectorOf(base_) - g * Params::Unit(j)))) / (2 * g);
    }
    return s;
  }

  const Outlook& outlookAt(double time) const
  {
    const auto k = static_cast<size_t>(std::lround(std::clamp(time / kStep, 0.0, static_cast<double>(knots_.size() - 1))));
    return outlooks_[std::min((k + kSparse / 2) / kSparse, outlooks_.size() - 1)];
  }

private:
  static constexpr int kSparse = 4;  // an outlook for every so many knots
  struct Loop
  {
    Eigen::Matrix<float, kX, kX> x;
    Eigen::Matrix<float, kX, kD> d;
    Eigen::Matrix<float, 4, kX>  pull_x;
    Eigen::Matrix<float, 4, kD>  pull_d;
  };

  /// From the slopes of the closed loop: what it will do.
  void foresee()
  {
    const size_t last = knots_.size() - 1;
    outlooks_.resize(last / kSparse + 1);
    for (size_t n = 0; n < outlooks_.size(); ++n) {
      const size_t from = n * kSparse;
      for (int j = 0; j < Outlook::kTimes; ++j) {
        const size_t                at = from + static_cast<size_t>((j + 1) * Outlook::kApart);
        const Loop&                 then = loop_[std::min(at, last)];
        Eigen::Matrix<float, 4, kX> x = then.pull_x;
        Eigen::Matrix<float, 4, kD> d = then.pull_d;
        for (size_t k = at; k-- > from;) {
          const Loop& loop = loop_[std::min(k, last)];
          d += x * loop.d;
          x = (x * loop.x).eval();
        }
        outlooks_[n].x.middleRows<4>(4 * j) = x, outlooks_[n].d.middleRows<4>(4 * j) = d;
        outlooks_[n].planned.segment<4>(4 * j) = this->tensions(knots_[std::min(at, last)].x, base_).cast<float>();
      }
    }
    loop_.clear(), loop_.shrink_to_fit();
  }

  void wish(const Plan& plan)
  {
    const Vehicle& vehicle = model_.vehicle();
    const size_t   count = static_cast<size_t>(std::lround((plan.duration() + kSettle) / kStep)) + 1;  // and some hover, in which the motion comes to rest
    const bool     still = plan.duration() < 1.5 && (plan.state(0) - plan.state(1)).norm() < 1e-9;
    std::vector<WholeBody> bodies;
    for (int i = 0; i < 4; ++i) {
      bodies.emplace_back(vehicle);
      bodies.back().follow(ownPath(vehicle, plan, 0.0, i));
    }
    wanted_.resize(still ? 1 : count);
    std::array<Eigen::Quaterniond, 4> turn;
    turn.fill(Eigen::Quaterniond::Identity());
    for (size_t k = 0; k < wanted_.size(); ++k) {
      const double t = static_cast<double>(k) * kStep;
      const State  s = plan.state(t);
      World&       x = wanted_[k].x;
      x.load = {part(s, at::position), part(s, at::velocity), attitude(s).normalized(), part(s, at::body_rate)};
      for (int i = 0; i < 4; ++i) {
        const Motion m = bodies[i].at(t);
        turn[i] = (Eigen::Quaterniond::FromTwoVectors(turn[i] * Vec3::UnitZ(), m.up) * turn[i]).normalized();
        const Eigen::Quaterniond back = turn[i].conjugate();
        x.uav[i] = {m.centre + m.pull * (1 / vehicle.cable_stiffness - 1 / kStiffness - base_.soft), m.velocity, turn[i], back * m.rate};
        x.push[i] = {m.thrust, vehicle.uav_inertia.cwiseProduct(back * m.spin_up) - vehicle.uav_hook.cross(back * m.pull)};
        x.push[i].torque.z() = 0;
      }
    }
    for (size_t k = 0; k < wanted_.size(); ++k) {
      const size_t next = std::min(k + 1, wanted_.size() - 1), last = k > 0 ? k - 1 : 0;
      const double over = std::max<double>(1.0, static_cast<double>(next - last)) * kStep;
      for (int i = 0; i < 4; ++i) {
        const Pushing &a = wanted_[last].x.push[i], &b = wanted_[next].x.push[i], &now = wanted_[k].x.push[i];
        const double   lead = vehicle.rotor_lag / over;
        wanted_[k].u.segment<3>(3 * i) << now.thrust + lead * (b.thrust - a.thrust), (now.torque + lead * (b.torque - a.torque)).head<2>();
      }
    }
  }

  void forward()
  {
    std::vector<Knot> next(knots_.size());
    next[0].x = wanted_[0].x;
    for (size_t k = 0; k < knots_.size(); ++k) {
      next[k].u = knots_[k].u + ahead_[k] - gains_[k].x.cast<double>() * errorOf(next[k].x, knots_[k].x);
      if (k + 1 < knots_.size()) {
        next[k + 1].x = model_.step(next[k].x, next[k].u, base_, kStep, kInner, false);
      }
    }
    knots_ = std::move(next);
  }

  /// @p improve: also the change of the commands that would bring the motion nearer to the wish.
  void backward(bool improve)
  {
    using Square = Eigen::Matrix<double, kX, kX>;
    using ByP = Eigen::Matrix<double, kX, kD + 1>;  // the last column is the slope of the cost: like an unknown that is always one
    const auto sq = [](double size) { return 1 / (size * size); };
    const Weights& w = weights_;
    Error    q;
    Commands r, slew;
    q.head<kLoad>() << Vec3::Constant(sq(w.load_p)), Vec3::Constant(sq(w.load_v)), Vec3::Constant(sq(w.load_tilt)), Vec3::Constant(sq(w.load_rate));
    for (int i = 0; i < 4; ++i) {
      q.segment<kUav>(uavAt(i)) << Vec3::Constant(sq(w.uav_p)), Vec3::Constant(sq(w.uav_v)), sq(w.uav_tilt), sq(w.uav_tilt), sq(w.uav_rate),
        sq(w.uav_rate), 0, 0, 0;
      r.segment<3>(3 * i) << sq(w.thrust), sq(w.torque), sq(w.torque);
      slew.segment<3>(3 * i) << sq(w.thrust_slew), sq(w.torque_slew), sq(w.torque_slew);
      q.segment<3>(uavAt(i) + 10) = slew.segment<3>(3 * i);
    }
    Params keep = Params::Ones();
    keep.segment<3>(4).setConstant(std::exp(-kStep / knob("force_time", 3.0)));

    Square      p = Square::Zero();
    ByP         n = ByP::Zero();
    const auto  one = [&](size_t k, const Slopes& s) {
      ByP d = n;
      d.leftCols<kP>() = n.leftCols<kP>() * keep.asDiagonal();
      d.leftCols<kP>() += p * s.d;
      const Eigen::Matrix<double, kU, kX> up = s.u.transpose() * p;
      Eigen::Matrix<double, kU, kU>       huu = up * s.u;
      huu.diagonal() += r + slew;
      Eigen::Matrix<double, kU, kX> hux = up * s.x;
      Eigen::Matrix<double, kU, kD + 1> hud = s.u.transpose() * d;
      const Error off = errorOf(knots_[k].x, wanted_[k].x);
      Commands    rest;
      for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 3; ++j) {
          hux(3 * i + j, uavAt(i) + 10 + j) -= slew[3 * i + j];
        }
        const Pushing& now = knots_[k].x.push[i];
        rest.segment<3>(3 * i) = knots_[k].u.segment<3>(3 * i) - Vec3(now.thrust, now.torque.x(), now.torque.y());
      }
      rest = slew.cwiseProduct(rest);
      hud.col(kD) += r.cwiseProduct(knots_[k].u - wanted_[k].u) + rest;
      const Eigen::LLT<Eigen::Matrix<double, kU, kU>> solve(huu);
      const Eigen::Matrix<double, kU, kX>             gain = solve.solve(hux);
      const Eigen::Matrix<double, kU, kD + 1>         feed = solve.solve(hud);
      ByP next = s.x.transpose() * d - hux.transpose() * feed;
      Error slope = q.cwiseProduct(off);
      for (int i = 0; i < 4; ++i) {
        slope.segment<3>(uavAt(i) + 10) = -rest.segment<3>(3 * i);
      }
      next.col(kD) += slope;
      const double tight = sq(w.tension);
      next.leftCols<kP>() += tight * s.pull_x.transpose() * s.pull_d;
      next.middleCols<4>(kP) -= tight * s.pull_x.transpose();
      if (improve) {
        next.col(kD) += tight * s.pull_x.transpose() * (this->tensions(knots_[k].x, base_) - this->tensions(wanted_[k].x, base_));
      }
      Square back = s.x.transpose() * (p * s.x) - hux.transpose() * gain;
      back.diagonal() += q;
      back += tight * s.pull_x.transpose() * s.pull_x;
      p = 0.5 * (back + back.transpose());
      n = next;
      gains_[k].x = gain.cast<float>();
      if (last_pass_ && knob("floor", 0) > 0) {  // for the outlook
        loop_[k].x = (s.x - s.u * gain).cast<float>(), loop_[k].d.setZero();
        loop_[k].d.leftCols<kP>() = s.d.cast<float>();
        loop_[k].d -= (s.u * feed.leftCols<kD>()).cast<float>();
        loop_[k].pull_x = s.pull_x.cast<float>(), loop_[k].pull_d.setZero(), loop_[k].pull_d.leftCols<kP>() = s.pull_d.cast<float>();
      }
      gains_[k].d = feed.leftCols<kD>().cast<float>();
      ahead_[k] = improve ? Commands(-feed.col(kD)) : Commands(Commands::Zero());
    };
    const size_t last = knots_.size() - 1;
    const Slopes end = slopes(knots_[last]);
    for (int k = 0; k < 1600; ++k) {  // hovering there for ever
      const Eigen::Matrix<float, kU, kX> before = gains_[last].x;
      one(last, end);
      if (k > 50 && (gains_[last].x - before).cwiseAbs().maxCoeff() < 1e-5f * gains_[last].x.cwiseAbs().maxCoeff()) {
        break;
      }
    }
    if (std::getenv("RICCATI_verbose")) {
      std::fprintf(stderr, "gain at the end %g\n", static_cast<double>(gains_[last].x.cwiseAbs().maxCoeff()));
    }
    for (size_t k = last; k-- > 0;) {
      one(k, slopes(knots_[k]));
    }
  }

  Model                 model_;
  Unknown               base_{};
  Weights               weights_;
  std::vector<Knot>     wanted_, knots_;
  std::vector<Gain>     gains_, sharp_, gentle_;
  std::vector<Commands> ahead_;
  std::vector<Loop>     loop_;
  std::vector<Outlook>  outlooks_;
  bool                  last_pass_{false};
};

/// One design for each plan and process: the flights of a duel share it.
inline std::shared_ptr<const Design> designFor(const Vehicle& vehicle, const Plan& plan, double stiffness)
{
  static std::vector<std::pair<State, std::shared_ptr<const Design>>> made;
  const State mark = plan.state(0) + plan.state(0.37 * plan.duration()) + State::Constant(plan.duration() + 1e3 / stiffness);
  for (const auto& [m, design] : made) {
    if ((m - mark).norm() < 1e-9) {
      return design;
    }
  }
  made.emplace_back(mark, std::make_shared<const Design>(vehicle, plan, Weights{}, static_cast<int>(knob("iterations", 4)), stiffness));
  return made.back().second;
}

}  // namespace slung_load::lab::riccati
