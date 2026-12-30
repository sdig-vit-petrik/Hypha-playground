#include "slung_load/hover_gain.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace slung_load::whole {

namespace {

using Square = Eigen::Matrix<double, kX, kX>;
using ByU = Eigen::Matrix<double, kX, kU>;
using ByP = Eigen::Matrix<double, kX, kP>;
using Inner = Eigen::Matrix<double, kU, kU>;

/// The cost to come of hovering for ever: the fixed point of the backward pass, by doubling its length each time.
Square costToCome(const Slopes& s, const Square& q, const ByU& cross, const Inner& r)
{
  constexpr int kMost = 40;
  const Inner   inverse = r.inverse();
  Square        a = s.x - s.u * inverse * cross.transpose(), g = s.u * inverse * s.u.transpose(), h = q - cross * inverse * cross.transpose();
  for (int k = 0; k < kMost; ++k) {
    const Eigen::PartialPivLU<Square> solve(Square::Identity() + g * h);
    const Square                      wa = solve.solve(a), wg = solve.solve(g), more = a.transpose() * h * wa, wider = g + a * wg * a.transpose();
    a = (a * wa).eval();
    g = 0.5 * (wider + wider.transpose());
    h += 0.5 * (more + more.transpose());
    if (!h.allFinite()) {
      break;
    }
    if (more.norm() < 1e-10 * h.norm()) {
      return h;
    }
  }
  throw std::runtime_error("no gain holds this formation");
}

}  // namespace

HoverGain hoverGain(const Slopes& s, const Weights& weights)
{
  Error    q;
  Commands r, slew;
  costs(weights, q, r, slew);
  const double tight = 1 / (weights.tension * weights.tension), forget = std::exp(-kDesignStep / weights.force_time);
  Square       qq = q.asDiagonal();
  qq += tight * s.pull_x.transpose() * s.pull_x;
  ByU cross = ByU::Zero();
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) {
      cross(uavAt(i) + 10 + j, 3 * i + j) = -slew[3 * i + j];
    }
  }
  const Inner  rr = (r + slew).asDiagonal();
  const Square p = costToCome(s, qq, cross, rr);

  const Eigen::LLT<Inner> solve(s.u.transpose() * p * s.u + rr);
  HoverGain               gain;
  gain.x = solve.solve(s.u.transpose() * p * s.x + cross.transpose());
  const Square closed = s.x - s.u * gain.x;
  // what an unknown that stays will cost, for ever
  ByP n;
  const Eigen::PartialPivLU<Square> stays(Square::Identity() - closed.transpose()), fades(Square::Identity() - forget * closed.transpose());
  const ByP from = closed.transpose() * (p * s.d) + tight * s.pull_x.transpose() * s.pull_d;
  for (int j = 0; j < kP; ++j) {
    const bool force = j >= 4 && j < 7;
    n.col(j) = (force ? fades : stays).solve(from.col(j));
    n.col(j) *= force ? forget : 1.0;
  }
  gain.d = solve.solve(s.u.transpose() * (n + p * s.d));
  gain.slowest = closed.eigenvalues().cwiseAbs().maxCoeff();
  if (!(gain.slowest < 1)) {
    throw std::runtime_error("no gain holds this formation");
  }
  return gain;
}

HoverTable::HoverTable(const Vehicle& vehicle, std::vector<Stop> stops, const Weights& weights)
  : model_(vehicle), stops_(std::move(stops))
{
  if (stops_.empty() || std::ranges::adjacent_find(stops_, [](const Stop& a, const Stop& b) { return !(a.time < b.time); }) != stops_.end()) {
    throw std::invalid_argument("HoverTable: the stops are not in the order of time");
  }
  Weights loose = weights;
  loose.load_p = weights.gentle;
  for (const Stop& stop : stops_) {
    const Slopes s = slopes(model_, stop.knot, stop.base);
    const auto   made = [&](const Weights& by) {
      const HoverGain gain = hoverGain(s, by);
      return Gain{gain.x.cast<float>(), gain.d.cast<float>()};
    };
    sharp_.push_back(made(weights)), gentle_.push_back(made(loose));
  }
}

std::pair<size_t, double> HoverTable::place(double time) const
{
  const auto after = std::ranges::upper_bound(stops_, time, {}, &Stop::time);
  if (after == stops_.begin()) {
    return {0, 0.0};
  }
  const auto k = static_cast<size_t>(after - stops_.begin()) - 1;
  return {k, after == stops_.end() ? 0.0 : (time - stops_[k].time) / (stops_[k + 1].time - stops_[k].time)};
}

const Unknown& HoverTable::base(double time) const
{
  const auto [k, s] = this->place(time);
  return stops_[s < 0.5 ? k : k + 1].base;
}

Knot HoverTable::at(double time) const
{
  const auto [k, s] = this->place(time);
  if (k + 1 == stops_.size() || time < stops_.front().time) {
    return stops_[k].knot;
  }
  const Knot & from = stops_[k].knot, &to = stops_[k + 1].knot;
  const Error  way = errorOf(to.x, from.x);
  Knot         now{moved(from.x, s * way), (1 - s) * from.u + s * to.u};
  const double rate = 1 / (stops_[k + 1].time - stops_[k].time);
  now.x.load.v = rate * way.segment<3>(0);
  now.x.load.w = rate * way.segment<3>(6);
  for (int i = 0; i < 4; ++i) {
    now.x.uav[i].v = rate * way.segment<3>(uavAt(i));
    now.x.uav[i].w = Vec3(rate * way[uavAt(i) + 6], rate * way[uavAt(i) + 7], 0);
  }
  return now;
}

Gain HoverTable::gainAt(double time, double gentle) const
{
  const auto [k, s] = this->place(time);
  const size_t next = std::min(k + 1, stops_.size() - 1);
  const auto   g = static_cast<float>(gentle), t = static_cast<float>(s);
  const auto   mixed = [&](size_t n) {
    return Gain{(1 - g) * sharp_[n].x + g * gentle_[n].x, (1 - g) * sharp_[n].d + g * gentle_[n].d};
  };
  const Gain a = mixed(k), b = mixed(next);
  return {(1 - t) * a.x + t * b.x, (1 - t) * a.d + t * b.d};
}

}  // namespace slung_load::whole
