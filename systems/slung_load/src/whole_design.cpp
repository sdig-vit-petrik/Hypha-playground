#include "slung_load/whole_design.h"

#include "slung_load/formation_mpc.h"
#include "slung_load/trajectory.h"

#include <Eigen/Cholesky>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>

#include <unistd.h>

namespace slung_load::whole {

Design::Design(const Vehicle& vehicle, const Plan& plan, const std::string& folder, const Weights& weights) : model_(vehicle), weights_(weights)
{
  const std::string file = folder.empty() ? std::string{} : fileOf(folder, vehicle, plan, {}, weights);
  if (this->read(file)) {
    return;
  }
  this->wish(plan);
  knots_ = wanted_;
  // from the wish, which no model obeys, to a motion that one does: what is missing from one knot to the next is closed by as much in each pass as goes well
  this->seek(kPasses);
  weights_ = weights;
  this->backward(false);
  sharp_ = gains_;
  weights_.load_p = weights.gentle;  // a second gain about the same motion
  this->backward(false);
  gentle_ = std::move(gains_);
  this->write(file);
}

Design::Design(const Vehicle& vehicle, const Plan& plan, const Left& left, const Design& whole, const std::string& folder, const Weights& weights)
  : model_(vehicle, left), weights_(weights)
{
  const std::string file = folder.empty() ? std::string{} : fileOf(folder, vehicle, plan, left, weights);
  const Vec3        hangs(0, 0, left.hangs ? -vehicle.uav_mass * vehicle.gravity : 0.0);
  base_.force = hangs;
  if (this->read(file)) {
    return;
  }
  if (left.hangs) {
    this->wishUpright(plan, whole);
  } else {
    wanted_ = whole.knots_;
  }
  knots_ = wanted_;
  wanted_pulls_.resize(knots_.size());
  for (size_t k = 0; k < knots_.size(); ++k) {
    wanted_pulls_[k].setConstant(this->tensions(wanted_[k].x, base_).sum() / 3 + hangs.norm() / 3);
    if (!left.hangs) {  // the one that is free makes room
      wanted_[k].x.uav[left.without].p += weights.left_aside * (wanted_[k].x.uav[left.without].p - wanted_[k].x.load.p).normalized();
    }
  }
  weights_.load_tilt = 1.0, weights_.uav_p = weights.left_uav_free, weights_.thrust = 20.0, weights_.tension = 10.0;  // while the motion is sought
  weights_.uav_v = 1.0, weights_.uav_tilt = 0.6;
  free_start_ = true;
  if (left.hangs) {
    model_ = Model(vehicle, {left.without, true, 1.0}), base_.force.setZero();
    this->seek(kPasses);
  }
  constexpr int kSteps = 12;
  for (int k = 1; k <= kSteps; ++k) {
    const double part = 1 - static_cast<double>(k) / kSteps;
    model_ = Model(vehicle, {left.without, left.hangs, part}), base_.force = (1 - part) * hangs;
    this->seek(k < kSteps ? 1 : 3 * kPasses);
  }
  weights_ = weights;
  weights_.load_p = weights.left_load_p, weights_.uav_p = weights.left_uav_p, weights_.force_time = weights.left_force_time;
  this->backward(false);
  sharp_ = std::move(gains_);
  this->write(file);
}

double Design::last() const
{
  const auto most = static_cast<double>(knots_.size() - 1);
  return model_.left().without < 0 ? most : std::max(0.0, most - (kSettle - kRest) / kStep);
}

Knot Design::at(double time) const
{
  const double place = std::clamp(time / kStep, 0.0, this->last());
  const size_t k = std::min(static_cast<size_t>(place + 1e-6), knots_.size() - 1);
  const double s = std::clamp(place - static_cast<double>(k), 0.0, 1.0);
  if (model_.left().without >= 0 && place == this->last()) {
    Knot rest = knots_[k];
    for (Body* body : {&rest.x.load, &rest.x.uav[0], &rest.x.uav[1], &rest.x.uav[2], &rest.x.uav[3]}) {
      body->v.setZero(), body->w.setZero();
    }
    return rest;
  }
  if (k + 1 >= knots_.size() || s < 1e-6) {
    return knots_[k];
  }
  return {moved(knots_[k].x, s * errorOf(knots_[k + 1].x, knots_[k].x)), knots_[k].u};
}

Gain Design::gainAt(double time, double gentle) const
{
  const auto k = static_cast<size_t>(std::lround(std::clamp(time / kStep, 0.0, this->last())));
  const auto g = static_cast<float>(gentle);
  if (g == 0 || gentle_.empty()) {
    return sharp_[k];
  }
  return {(1 - g) * sharp_[k].x + g * gentle_[k].x, (1 - g) * sharp_[k].d + g * gentle_[k].d};
}

Eigen::Vector4d Design::tensions(const World& x, const Unknown& d) const
{
  Eigen::Vector4d t;
  for (int i = 0; i < 4; ++i) {
    t[i] = model_.pull(x.load, x.uav[i], i, d, false).tension;
  }
  return t;
}

Design::Slopes Design::slopes(const Knot& at, const Unknown& base, bool quick) const
{
  Slopes           s;
  constexpr double e = 1e-5;
  const World      after = model_.step(at.x, at.u, base, kStep, kInner, false);
  const auto       go = [&](const World& x, const Commands& u, const Unknown& d) { return errorOf(model_.step(x, u, d, kStep, kInner, false), after); };
  if (quick) {
    const Eigen::Vector4d pulls = this->tensions(at.x, base);
    for (int j = 0; j < kX; ++j) {
      const World up = moved(at.x, 1e-6 * Error::Unit(j));
      s.x.col(j) = go(up, at.u, base) / 1e-6, s.pull_x.col(j) = (this->tensions(up, base) - pulls) / 1e-6;
    }
    for (int j = 0; j < kU; ++j) {
      s.u.col(j) = go(at.x, at.u + 1e-6 * Commands::Unit(j), base) / 1e-6;
    }
    s.d.setZero(), s.pull_d.setZero();
    return s;
  }
  for (int j = 0; j < kX; ++j) {
    const World up = moved(at.x, e * Error::Unit(j)), down = moved(at.x, -e * Error::Unit(j));
    s.x.col(j) = (go(up, at.u, base) - go(down, at.u, base)) / (2 * e);
    s.pull_x.col(j) = (this->tensions(up, base) - this->tensions(down, base)) / (2 * e);
  }
  for (int j = 0; j < kU; ++j) {
    s.u.col(j) = (go(at.x, at.u + e * Commands::Unit(j), base) - go(at.x, at.u - e * Commands::Unit(j), base)) / (2 * e);
  }
  for (int j = 0; j < kP; ++j) {
    const double  g = j == 7 ? 1e-7 : 1e-5;
    const Unknown up = unknownOf(vectorOf(base) + g * Params::Unit(j)), down = unknownOf(vectorOf(base) - g * Params::Unit(j));
    s.d.col(j) = (go(at.x, at.u, up) - go(at.x, at.u, down)) / (2 * g);
    s.pull_d.col(j) = (this->tensions(at.x, up) - this->tensions(at.x, down)) / (2 * g);
  }
  return s;
}

void Design::seek(int most)
{
  gains_.resize(knots_.size());
  ahead_.assign(knots_.size(), Commands::Zero());
  gaps_.assign(knots_.size(), Error::Zero());
  this->measure();
  for (int k = 0; k < most; ++k) {
    this->backward(true);
    if (!this->forward()) {
      break;
    }
  }
}

std::vector<Vec3> Design::tame(const Plan& plan, size_t count, double most)
{
  constexpr int    kEvery = 10;
  const double     h = kEvery * kStep;
  const long       n = static_cast<long>((count - 1) / kEvery) + 2;
  Eigen::MatrixXd  bend = Eigen::MatrixXd::Zero(n, n), wanted(n, 3), z = Eigen::MatrixXd::Zero(n, 3), u = z;
  for (long k = 0; k < n; ++k) {
    wanted.row(k) = part(plan.state(static_cast<double>(k) * h), at::position).transpose();
    for (long j : {k - 1, k, k + 1}) {  // at rest before and after
      bend(k, std::clamp(j, 0L, n - 1)) += (j == k ? -2.0 : 1.0) / (h * h);
    }
  }
  constexpr double                   kRho = 3e-3;
  const Eigen::LLT<Eigen::MatrixXd> solve(Eigen::MatrixXd(Eigen::MatrixXd::Identity(n, n) + kRho * bend.transpose() * bend));
  Eigen::MatrixXd                    p = wanted;
  for (int k = 0; k < 1500; ++k) {
    p = solve.solve(wanted + kRho * bend.transpose() * (z - u));
    const Eigen::MatrixXd a = bend * p + u;
    for (long j = 0; j < n; ++j) {
      z.row(j) = a.row(j) * std::min(1.0, most / std::max(a.row(j).norm(), 1e-9));
    }
    u = a - z;
  }
  std::vector<Vec3> way(count);
  for (size_t k = 0; k < count; ++k) {  // a spline through them
    const long   j = static_cast<long>(k) / kEvery;
    const double s = static_cast<double>(static_cast<long>(k) % kEvery) / kEvery;
    const auto   at = [&](long i) { return Vec3(p.row(std::clamp(i, 0L, n - 1)).transpose()); };
    const auto   curve = [&](long i) { return Vec3(at(i - 1) - 2 * at(i) + at(i + 1)); };
    way[k] = (1 - s) * at(j) + s * at(j + 1) - s * (1 - s) / 6 * ((2 - s) * curve(j) + (1 + s) * curve(j + 1));
  }
  return way;
}

void Design::wishUpright(const Plan& plan, const Design& whole)
{
  const Vehicle&          vehicle = model_.vehicle();
  const size_t            count = whole.knots_.size();
  const std::vector<Vec3> way = tame(plan, count, weights_.left_most);
  const World&            still = whole.knots_.front().x;
  Eigen::Matrix<double, 3, 4> lines;
  for (int i = 0; i < 4; ++i) {
    lines.col(i) = -model_.pull(still.load, still.uav[i], i, base_).direction;
  }
  const Eigen::Matrix<double, 4, 3> share = lines.transpose() * (lines * lines.transpose()).inverse();
  const auto                        speed = [&](size_t k) { return Vec3((way[std::min(k + 1, count - 1)] - way[k > 0 ? k - 1 : 0]) / (2 * kStep)); };
  std::array<Eigen::Quaterniond, 4> turn;
  turn.fill(Eigen::Quaterniond::Identity());
  wanted_.resize(count);
  for (size_t k = 0; k < count; ++k) {
    const Vec3 a = (speed(std::min(k + 4, count - 1)) - speed(k > 4 ? k - 4 : 0)) / (8 * kStep);
    const Eigen::Vector4d more = share * vehicle.load_mass * a;
    World&     x = wanted_[k].x;
    x.load = {way[k], speed(k), still.load.q, Vec3::Zero()};
    for (int i = 0; i < 4; ++i) {
      const double pull = model_.pull(still.load, still.uav[i], i, base_).tension + more[i];
      const Vec3   thrust = vehicle.uav_mass * (a + Vec3(0, 0, vehicle.gravity)) + pull * lines.col(i);
      turn[i] = (Eigen::Quaterniond::FromTwoVectors(turn[i] * Vec3::UnitZ(), thrust) * turn[i]).normalized();  // never about its own z
      // where the hook is decides on the pull, so it is the hook that keeps its place
      const Vec3 hook = still.uav[i].p + still.uav[i].q * vehicle.uav_hook - still.load.p + more[i] / kStiffness * lines.col(i);
      x.uav[i] = {way[k] + hook - turn[i] * vehicle.uav_hook, speed(k), turn[i], Vec3::Zero()};
      x.push[i] = {thrust.norm(), -vehicle.uav_hook.cross(x.uav[i].q.conjugate() * (-pull * lines.col(i)))};
      wanted_[k].u.segment<3>(3 * i) << x.push[i].thrust, x.push[i].torque.x(), x.push[i].torque.y();
    }
  }
}

void Design::wish(const Plan& plan)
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

void Design::measure()
{
  missing_ = 0;
  for (size_t k = 0; k + 1 < knots_.size(); ++k) {
    gaps_[k] = errorOf(model_.step(knots_[k].x, knots_[k].u, base_, kStep, kInner, false), knots_[k + 1].x);
    missing_ = std::max(missing_, gaps_[k].cwiseAbs().maxCoeff());
  }
}

double Design::costOf(const std::vector<Knot>& knots) const
{
  Error    q;
  Commands r, slew;
  this->sizes(q, r, slew);
  double sum = 0;
  for (size_t k = 0; k < knots.size(); ++k) {
    const Knot& at = knots[k];
    sum += errorOf(at.x, wanted_[k].x).cwiseAbs2().dot(q.cwiseProduct(notRotors())) + (at.u - wanted_[k].u).cwiseAbs2().dot(r) +
           (at.u - given(at.x)).cwiseAbs2().dot(slew) + this->beyond(at.x).squaredNorm() +
           this->uneven(at.x, k).squaredNorm() / (weights_.tension * weights_.tension);
  }
  return sum;
}

Eigen::Vector4d Design::uneven(const World& x, size_t k) const
{
  Eigen::Vector4d off = this->tensions(x, base_) - (wanted_pulls_.empty() ? this->tensions(wanted_[k].x, base_) : wanted_pulls_[k]);
  if (!model_.holds(0) || !model_.holds(1) || !model_.holds(2) || !model_.holds(3)) {
    off[model_.left().without] = 0;
  }
  return off;
}

Commands Design::given(const World& x)
{
  Commands c;
  for (int i = 0; i < 4; ++i) {
    c.segment<3>(3 * i) << x.push[i].thrust, x.push[i].torque.x(), x.push[i].torque.y();
  }
  return c;
}

Error Design::notRotors()
{
  Error e = Error::Ones();
  for (int i = 0; i < 4; ++i) {
    e.segment<3>(uavAt(i) + 10).setZero();
  }
  return e;
}

bool Design::forward()
{
  const double before = missing_ < 1e-6 ? this->costOf(knots_) : 1e300;
  for (double part = 1.0; part > 1e-3; part /= 2) {
    std::vector<Knot> next(knots_.size());
    next[0].x = free_start_ ? moved(knots_[0].x, part * start_) : wanted_[0].x;
    bool good = true;
    for (size_t k = 0; k < knots_.size() && good; ++k) {
      const Error off = errorOf(next[k].x, knots_[k].x);
      good = off.allFinite() && off.segment<3>(0).norm() < 2.0 && off.cwiseAbs().maxCoeff() < 100.0;
      for (int i = 0; i < 4; ++i) {
        good &= off.segment<2>(uavAt(i) + 6).norm() < 1.2;
      }
      next[k].u = knots_[k].u + part * ahead_[k] - gains_[k].x.cast<double>() * off;
      if (good && k + 1 < knots_.size()) {
        next[k + 1].x = moved(model_.step(next[k].x, next[k].u, base_, kStep, kInner, false), -(1 - part) * gaps_[k]);
      }
    }
    if (!good) {
      continue;
    }
    const double after = missing_ < 1e-6 ? this->costOf(next) : 0.0;
    if (after < before * (1 - 1e-4)) {
      knots_ = std::move(next);
      this->measure();
      return true;
    }
  }
  return false;
}

Design::Beyond Design::beyond(const World& x) const
{
  Beyond b = Beyond::Zero();
  if (model_.left().without < 0) {  // the plan has seen to that
    return b;
  }
  const Eigen::Vector4d pulls = this->tensions(x, base_);
  for (int i = 0; i < 4; ++i) {
    if (model_.holds(i)) {
      b[3 * i] = std::min(0.0, pulls[i] - 4.0) / 0.5;
    }
    const double thrust = x.push[i].thrust, tilt = std::acos(std::clamp((x.uav[i].q * Vec3::UnitZ()).z(), -1.0, 1.0));
    b[3 * i + 1] = (std::min(0.0, thrust - 14.0) + std::max(0.0, thrust - 90.0)) / 2.0;
    b[3 * i + 2] = std::max(0.0, tilt - 1.2) / 0.03;
  }
  for (int n = 12, i = 0; i < 4; ++i) {
    for (int j = 0; j < i; ++j, ++n) {
      b[n] = std::min(0.0, (x.uav[i].p - x.uav[j].p).norm() - weights_.left_apart) / 0.05;
    }
  }
  return b;
}

void Design::sizes(Error& q, Commands& r, Commands& slew) const
{
  const auto sq = [](double size) { return 1 / (size * size); };
  const Weights& w = weights_;
  q.head<kLoad>() << Vec3::Constant(sq(w.load_p)), Vec3::Constant(sq(w.load_v)), Vec3::Constant(sq(w.load_tilt)), Vec3::Constant(sq(w.load_rate));
  for (int i = 0; i < 4; ++i) {
    q.segment<kUav>(uavAt(i)) << Vec3::Constant(sq(w.uav_p)), Vec3::Constant(sq(w.uav_v)), sq(w.uav_tilt), sq(w.uav_tilt), sq(w.uav_rate),
      sq(w.uav_rate), 0, 0, 0;
    r.segment<3>(3 * i) << sq(w.thrust), sq(w.torque), sq(w.torque);
    slew.segment<3>(3 * i) << sq(w.thrust_slew), sq(w.torque_slew), sq(w.torque_slew);
    q.segment<3>(uavAt(i) + 10) = slew.segment<3>(3 * i);
  }
}

void Design::backward(bool improve)
{
  using Square = Eigen::Matrix<double, kX, kX>;
  using ByP = Eigen::Matrix<double, kX, kP + 1>;  // the last column is the slope of the cost: like an unknown that is always one
  const auto sq = [](double size) { return 1 / (size * size); };
  const Weights& w = weights_;
  Error    q;
  Commands r, slew;
  this->sizes(q, r, slew);
  Params keep = Params::Ones();
  keep.segment<3>(4).setConstant(std::exp(-kStep / w.force_time));

  Square p = end_p_;
  ByP    n = ByP::Zero();
  const auto  one = [&](size_t k, const Slopes& s) {
    ByP d = n;
    d.leftCols<kP>() = n.leftCols<kP>() * keep.asDiagonal();
    d.leftCols<kP>() += p * s.d;
    if (improve) {
      d.col(kP) += p * gaps_[k];
    }
    const Eigen::Matrix<double, kU, kX> up = s.u.transpose() * p;
    Eigen::Matrix<double, kU, kU>       huu = up * s.u;
    huu.diagonal() += r + slew;
    Eigen::Matrix<double, kU, kX> hux = up * s.x;
    Eigen::Matrix<double, kU, kP + 1> hud = s.u.transpose() * d;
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
    hud.col(kP) += r.cwiseProduct(knots_[k].u - wanted_[k].u) + rest;
    const Eigen::LLT<Eigen::Matrix<double, kU, kU>> solve(huu);
    const Eigen::Matrix<double, kU, kX>             gain = solve.solve(hux);
    const Eigen::Matrix<double, kU, kP + 1>         feed = solve.solve(hud);
    ByP next = s.x.transpose() * d - hux.transpose() * feed;
    Error slope = q.cwiseProduct(off);
    for (int i = 0; i < 4; ++i) {
      slope.segment<3>(uavAt(i) + 10) = -rest.segment<3>(3 * i);
    }
    next.col(kP) += slope;
    const double tight = sq(w.tension);
    next.leftCols<kP>() += tight * s.pull_x.transpose() * s.pull_d;
    if (improve) {
      next.col(kP) += tight * s.pull_x.transpose() * this->uneven(knots_[k].x, k);
    }
    Square back = s.x.transpose() * (p * s.x) - hux.transpose() * gain;
    back.diagonal() += q;
    back += tight * s.pull_x.transpose() * s.pull_x;
    if (improve && model_.left().without >= 0) {
      const Beyond now = this->beyond(knots_[k].x);
      if (now.cwiseAbs().maxCoeff() > 0) {
        Eigen::Matrix<double, kLimits, kX> slopes;
        for (int j = 0; j < kX; ++j) {
          slopes.col(j) = (this->beyond(moved(knots_[k].x, 1e-5 * Error::Unit(j))) - this->beyond(moved(knots_[k].x, -1e-5 * Error::Unit(j)))) / 2e-5;
        }
        back += slopes.transpose() * slopes, next.col(kP) += slopes.transpose() * now;
      }
    }
    p = 0.5 * (back + back.transpose());
    n = next;
    gains_[k].x = gain.cast<float>();
    gains_[k].d = feed.leftCols<kP>().cast<float>();
    ahead_[k] = improve ? Commands(-feed.col(kP)) : Commands(Commands::Zero());
  };
  const size_t last = knots_.size() - 1;
  const Slopes end = slopes(knots_[last], base_, improve);
  for (int k = 0; k < 1600; ++k) {  // hovering there for ever
    const Eigen::Matrix<float, kU, kX> before = gains_[last].x;
    one(last, end);
    if (k > (improve ? 20 : 400) && (gains_[last].x - before).cwiseAbs().maxCoeff() < 1e-5f * gains_[last].x.cwiseAbs().maxCoeff()) {
      break;
    }
  }
  end_p_ = p;
  for (size_t k = last; k-- > 0;) {
    one(k, slopes(knots_[k], base_, improve));
  }
  if (improve && free_start_) {  // the start that would cost least
    start_ = -(p + 1e-3 * Square::Identity()).ldlt().solve(n.col(kP));
    start_ *= std::min(1.0, 0.5 / start_.cwiseAbs().maxCoeff());
  }
}

std::string Design::fileOf(const std::string& folder, const Vehicle& vehicle, const Plan& plan, const Left& left, const Weights& weights)
{
  std::uint64_t mark = 14695981039346656037ull;
  const auto    add = [&](const void* data, size_t size) {
    for (size_t k = 0; k < size; ++k) {
      mark = (mark ^ static_cast<const unsigned char*>(data)[k]) * 1099511628211ull;
    }
  };
  constexpr int kVersion = 14;  // another one with each change of this file, the weights or the model
  add(&kVersion, sizeof kVersion), add(&vehicle, sizeof vehicle), add(&weights, sizeof weights);
  const int which = left.without + (left.hangs ? 10 : 0);
  add(&which, sizeof which);
  for (double t = 0; t <= plan.duration() + 0.1; t += 0.05) {
    const State s = plan.state(t);
    add(s.data(), sizeof(double) * kStates);
  }
  char name[32];
  std::snprintf(name, sizeof name, "/%016llx", static_cast<unsigned long long>(mark));
  return folder + name;
}

bool Design::read(const std::string& file)
{
  std::ifstream in(file, std::ios::binary);
  if (file.empty() || !in) {
    return false;
  }
  constexpr size_t kMost = 100'000;  // knots: a file that says more is none
  const auto       get = [&](auto& all) {
    size_t count = 0;
    in.read(reinterpret_cast<char*>(&count), sizeof count);
    all.resize(in && count < kMost ? count : 0);
    in.read(reinterpret_cast<char*>(all.data()), static_cast<std::streamsize>(all.size() * sizeof(all[0])));
  };
  get(knots_), get(sharp_), get(gentle_);
  if (!in || knots_.empty() || sharp_.size() != knots_.size()) {
    knots_.clear(), sharp_.clear(), gentle_.clear();
    return false;
  }
  return true;
}

void Design::write(const std::string& file) const
{
  if (file.empty()) {
    return;
  }
  std::error_code ignored;  // without the file the next start makes the design again
  std::filesystem::create_directories(std::filesystem::path(file).parent_path(), ignored);
  const std::string part = file + "." + std::to_string(getpid());
  std::ofstream     out(part, std::ios::binary);
  const auto        put = [&](const auto& all) {
    const size_t count = all.size();
    out.write(reinterpret_cast<const char*>(&count), sizeof count);
    out.write(reinterpret_cast<const char*>(all.data()), static_cast<std::streamsize>(count * sizeof(all[0])));
  };
  put(knots_), put(sharp_), put(gentle_);
  out.close();
  if (out) {
    std::filesystem::rename(part, file, ignored);
  } else {
    std::filesystem::remove(part, ignored);
  }
}

std::shared_ptr<const Designs> makeDesigns(const Vehicle& vehicle, const Plan& plan, const std::string& folder, bool losses)
{
  auto designs = std::make_shared<Designs>();
  designs->whole = std::make_shared<const Design>(vehicle, plan, folder);
  if (!losses) {
    return designs;
  }
  std::atomic<int>         next = 0;
  std::vector<std::thread> workers;
  for (int n = 0; n < 3; ++n) {
    workers.emplace_back([&] {
      for (int k = next++; k < 8; k = next++) {
        (k < 4 ? designs->cut : designs->dead)[k % 4] = std::make_shared<const Design>(vehicle, plan, Left{k % 4, k >= 4}, *designs->whole, folder);
      }
    });
  }
  for (std::thread& worker : workers) {
    worker.join();
  }
  return designs;
}

std::map<std::string, Course> makeCourses(const Vehicle& vehicle, const std::map<std::string, Plan>& plans, const std::string& folder, bool losses)
{
  constexpr double              kSame = 0.05;  // of a state: m, and the directions of the cables
  constexpr double              kLongAgo = -1e12;  // s
  std::map<std::string, Course> courses;
  for (const auto& [name, plan] : plans) {
    courses[name].plan = makeDesigns(vehicle, plan, folder, losses);
  }
  for (auto& [name, course] : courses) {
    const State begin = plans.at(name).state(0);
    const auto  other = std::ranges::find_if(plans, [&](const auto& each) {
      const State end = each.second.state(each.second.duration());
      bool        same = (part(end, at::position) - part(begin, at::position)).norm() < kSame;
      for (int i = 0; i < kUavs; ++i) {
        same &= (part(end, at::cable(i)) - part(begin, at::cable(i))).norm() < kSame;
      }
      return same;
    });
    course.before = other != plans.end() ? courses.at(other->first).plan : makeDesigns(vehicle, Plan::still(begin, 2.0), folder, losses);
    course.before_start = kLongAgo;
  }
  return courses;
}

std::string designFolder()
{
  const auto from = [](const char* name) { return std::string(std::getenv(name) != nullptr ? std::getenv(name) : ""); };
  if (const std::string cache = from("XDG_CACHE_HOME"); !cache.empty()) {
    return cache + "/slung_load";
  }
  const std::string home = from("HOME");
  return home.empty() ? std::string{} : home + "/.cache/slung_load";
}

}  // namespace slung_load::whole
