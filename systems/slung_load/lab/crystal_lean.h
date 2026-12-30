#pragma once

/// @file
/// The same for a load that may lean: two more variables. Three cables at three corners of a rectangle cannot carry it level, for the middle is on a side of their
/// triangle: after a cable is lost the load must lean, or the third cable lies in its plane.

#include "crystal.h"

namespace slung_load::lab::crystal {

template<int N>
class Leaning
{
public:
  using Shape = Crystal<N>;
  using Pulls = typename Shape::Pulls;
  static constexpr int kAll = Shape::kFree + 2;
  using All = Eigen::Matrix<double, kAll, 1>;
  using Curve = Eigen::Matrix<double, kAll, kAll>;

  explicit Leaning(const Machine<N>& m, const Dials& dials) : crystal(m, dials) {}

  Shape           crystal;
  Eigen::Vector2d lean{0, 0};         ///< a turn of the load about its x and y
  Pulls           f{Pulls::Zero()};   ///< on the load, in its own frame

  static Mat3 turnOf(const Eigen::Vector2d& a)
  {
    const double angle = a.norm();
    return angle < 1e-12 ? Mat3(Mat3::Identity()) : Eigen::AngleAxisd(angle, Vec3(a.x() / angle, a.y() / angle, 0)).toRotationMatrix();
  }
  Mat3  turn() const { return turnOf(lean); }
  Pulls world() const { return this->turn() * f; }

  /// `need` is that of the level frame.
  static Need seenFrom(const Need& need, const Mat3& R)
  {
    Need n = need;
    n.force = R.transpose() * need.force, n.up = R.transpose() * need.up, n.unknown = R.transpose() * need.unknown * R;
    for (Vec3& each : n.on_uav) {
      each = R.transpose() * each;
    }
    return n;
  }

  double value(const Eigen::Vector2d& a, const Pulls& from, const Need& need, Pulls* there = nullptr, Pulls* slope = nullptr, typename Shape::Look* look = nullptr) const
  {
    const Need  n = seenFrom(need, turnOf(a));
    const Pulls g = crystal.balance(from, n.force);
    const auto  o = crystal.look(g, n, slope);
    if (there != nullptr) {
      *there = g;
    }
    if (look != nullptr) {
      *look = o;
    }
    const Vec3& w = crystal.machine().gyration;
    return o.value + crystal.dials.price * 1e4 * (w.x() * a.x() * a.x() + w.y() * a.y() * a.y());
  }

  double slope(const Eigen::Vector2d& a, const Pulls& from, const Need& need, All& g) const
  {
    Pulls        there, s;
    const double v = this->value(a, from, need, &there, &s);
    g.template head<Shape::kFree>() = crystal.null().transpose() * s.reshaped();
    for (int k = 0; k < 2; ++k) {
      Eigen::Vector2d up = a, down = a;
      up[k] += 1e-4, down[k] -= 1e-4;
      g[Shape::kFree + k] = (this->value(up, there, need) - this->value(down, there, need)) / 2e-4;
    }
    return v;
  }

  /// One step of Newton, at most `most` newtons (one radian counts as ten). Says what J was before.
  double step(const Need& need, double part = 1.0, double most = 1e9)
  {
    f = crystal.balance(f, seenFrom(need, this->turn()).force);
    All          g, other;
    const double here = this->slope(lean, f, need, g);
    if (!std::isfinite(here)) {
      return here;
    }
    Curve h;
    for (int k = 0; k < kAll; ++k) {
      Pulls           beside = f;
      Eigen::Vector2d a = lean;
      if (k < Shape::kFree) {
        beside.reshaped() += 1e-4 * crystal.null().col(k);
      } else {
        a[k - Shape::kFree] += 1e-4;
      }
      this->slope(a, beside, need, other);
      h.col(k) = (other - g) / 1e-4;
    }
    // so that a radian and a newton count about alike
    All scale = All::Ones();
    scale.template tail<2>().setConstant(0.1);
    const Eigen::SelfAdjointEigenSolver<Curve> eigen(scale.asDiagonal() * (0.5 * (h + h.transpose())) * scale.asDiagonal());
    All by = eigen.eigenvectors() * ((eigen.eigenvectors().transpose() * (scale.asDiagonal() * g)).array() / -eigen.eigenvalues().array().abs().max(0.05)).matrix();
    by *= std::min(part, most / std::max(by.norm(), 1e-12));
    for (int tries = 0; tries < 10; ++tries, by *= 0.4) {
      Pulls next = f, there;
      next.reshaped() += crystal.null() * by.template head<Shape::kFree>();
      const Eigen::Vector2d a = lean + 0.1 * by.template tail<2>();
      if (this->value(a, next, need, &there) < here) {
        f = there, lean = a;
        break;
      }
    }
    return here;
  }
};

/// The machine without its cable `lost`.
inline Machine<3> without(const Machine<4>& m, int lost)
{
  Machine<3> three;
  for (int i = 0, j = 0; i < 4; ++i) {
    if (i != lost) {
      three.hooks[j++] = m.hooks[i];
    }
  }
  three.gyration = m.gyration, three.uav_mass = m.uav_mass, three.gravity = m.gravity, three.length = m.length, three.stiffness = m.stiffness, three.soft = m.soft;
  three.disc = m.disc, three.air = m.air, three.thrust_max = m.thrust_max, three.apart = m.apart, three.above = m.above, three.clear = m.clear;
  return three;
}

}  // namespace slung_load::lab::crystal
