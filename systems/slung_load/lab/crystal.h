#pragma once

/// @file
/// Crystal: the formation of n aircraft as the state of an optimiser. No angle and no template: what is chosen are the pulls f_i of the cables on the load.
///
/// Six equations tie the 3 n numbers to what the load needs (its weight, less what blows and pushes on it); the 3 n - 6 left are internal and free:
///     f = E^+ need + Z z                       E^+, Z: constant, in the frame of the load
///     J(z) = P(f) + price * D(f) + barriers    P, W: ideal induced power;  D, cm^2: mean square displacement of the load's matter
/// D is quasi-static: the load rests on cables whose aircraft give way like springs, pushed by the forces that nobody can tell beforehand, here with their
/// covariance `unknown`. J and its gradient are written out by hand, 1 us; a step of Newton takes the slopes of the gradient by differences, some 15 us.
/// A formation that would fall over has no J: the stiffness must be positive definite, and D grows without bound on the way there.

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace slung_load::lab::crystal {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;

inline Mat3 cross(const Vec3& v)
{
  return (Mat3() << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0).finished();
}

template<int N>
struct Machine
{
  std::array<Vec3, N> hooks;                 ///< on the load
  Vec3                gyration{0.03, 0.03, 0.06};  ///< m^2, inertia over mass
  double              uav_mass{4.0}, gravity{9.81};
  double              length{3.0}, stiffness{750.0};
  double              soft{32.0};            ///< N/m: what an aircraft gives way with, mass times gain
  double              disc{0.35}, air{1.225};
  double              thrust_max{100.0}, apart{0.9};
  double              above{0.0872};         ///< sine of the least angle of a cable above the load's own plane
  double              upright{0.0};          ///< cosine of the most that an aircraft may tilt; 0: nobody asks
  double              thrust_min{0.0};       ///< N
  double              clear{0.12};           ///< m, between two cables: they must not cross

  static Machine ring(double radius = 0.2 * std::sqrt(2.0), double height = 0.05)
  {
    Machine m;
    for (int i = 0; i < N; ++i) {
      const double a = M_PI / N - 2 * M_PI * i / N;
      m.hooks[i] = {radius * std::cos(a), radius * std::sin(a), height};
    }
    return m;
  }
};

/// What the load asks for, and what is not known of it.
struct Need
{
  Vec3   force{0, 0, 2.0 * 9.81};            ///< N, that the pulls must add up to: m (a + g) less wind and pushes
  Mat3   unknown{Mat3::Zero()};              ///< N^2, covariance of what nobody has told
  double lever{0.02};                        ///< m, by which it misses the middle
  double place{0.01}, length{0.01 / 1.7320508};  ///< m: errors of an aircraft's place on each axis, and of a cable
  std::array<Vec3, 8> on_uav{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};  ///< N, on each aircraft beside its weight and its cable: the air, less mass times acceleration
  Vec3   up{Vec3::UnitZ()};                  ///< the vertical times (g + a) / g, in the frame of the load: what an aircraft's mass weighs
};

struct Dials
{
  double price{1.0};       ///< W/cm^2
  double barrier{0.3};     ///< W
  double solid{3.0};       ///< W, of the conditions that are geometry: a cable must not lie on the load, aircraft and cables must not touch
  double edge{0.03};       ///< of a condition's slack (all are without unit): below it the barrier is a parabola, so that a start outside comes in
  double sigmas{3.0};      ///< that a cable keeps before it is slack
  bool   crossing{true};   ///< look at the distance between cables
};

/// -log c, and below the edge a parabola with the same value, slope and curvature.
inline double barrier(double c, double edge, double& slope)
{
  if (c > edge) {
    slope = -1 / c;
    return -std::log(c);
  }
  const double s = (c - 2 * edge) / edge;
  slope = s / edge;
  return 0.5 * (s * s - 1) - std::log(edge);
}

template<int N>
class Crystal
{
public:
  static constexpr int kPulls = 3 * N, kFree = 3 * N - 6;
  using Pulls = Eigen::Matrix<double, 3, N>;
  using Free = Eigen::Matrix<double, kFree, 1>;
  using Curve = Eigen::Matrix<double, kFree, kFree>;

  struct Look
  {
    double                       value{std::numeric_limits<double>::infinity()};
    double                       power{0}, off{0};        ///< W, cm^2
    double                       margin{0};               ///< the least of all conditions, > 0: all are kept
    Eigen::Matrix<double, N, 1>  sigma, tension;
    Mat6                         give;                    ///< compliance
    bool                         stands{false};
  };

  explicit Crystal(const Machine<N>& machine, const Dials& dials = {}) : dials(dials), m_(machine)
  {
    Eigen::Matrix<double, 6, kPulls> all;
    for (int i = 0; i < N; ++i) {
      all.template block<3, 3>(0, 3 * i).setIdentity();
      all.template block<3, 3>(3, 3 * i) = cross(m_.hooks[i]);
      Eigen::Matrix<double, 3, 6> b;
      b << Mat3::Identity(), -cross(m_.hooks[i]);
      square_[i] = b.transpose() * b;
    }
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(all, Eigen::ComputeFullV | Eigen::ComputeFullU);
    null_ = svd.matrixV().rightCols(kFree);
    // the last hooks of three on one side cannot turn the load about every axis with little force: such directions count as they are
    Eigen::MatrixXd inverse = Eigen::MatrixXd::Zero(kPulls, 6);
    for (int k = 0; k < 6; ++k) {
      inverse += svd.matrixV().col(k) * svd.matrixU().col(k).transpose() / svd.singularValues()[k];
    }
    wrench_ = all, back_ = inverse;
    weight_.setZero();
    weight_.diagonal() << 1, 1, 1, m_.gyration;
  }

  Dials dials;
  const Machine<N>& machine() const { return m_; }
  const Eigen::Matrix<double, kPulls, kFree>& null() const { return null_; }
  Machine<N>& change() { return m_; }

  /// The least change of the pulls that carries the need without a torque.
  Pulls balance(const Pulls& f, const Vec3& force) const
  {
    Vec6 lacks = -wrench_ * f.reshaped();
    lacks.template head<3>() += force;
    Pulls out = f;
    out.reshaped() += back_ * lacks;
    return out;
  }
  /// The same with a torque about the middle of the load.
  Pulls balance(const Pulls& f, const Vec3& force, const Vec3& torque) const
  {
    Vec6 lacks = -wrench_ * f.reshaped();
    lacks.template head<3>() += force, lacks.template tail<3>() += torque;
    Pulls out = f;
    out.reshaped() += back_ * lacks;
    return out;
  }
  Vec3 torqueOf(const Pulls& f) const { return wrench_.template bottomRows<3>() * f.reshaped(); }
  /// The least change that adds up to `force`, and leaves the torque as it is.
  Pulls more(const Pulls& f, const Vec3& force) const
  {
    Pulls out = f;
    out.reshaped() += back_.template leftCols<3>() * force;
    return out;
  }
  /// Of a change of the pulls, what does not move the load.
  Pulls inner(const Pulls& change) const
  {
    Pulls out;
    out.reshaped() = null_ * (null_.transpose() * change.reshaped());
    return out;
  }
  /// An upright cone, `angle` in radians, each cable straight outwards.
  Pulls cone(double angle, const Vec3& force) const
  {
    Pulls f;
    for (int i = 0; i < N; ++i) {
      const Eigen::Vector2d out = m_.hooks[i].template head<2>().normalized();
      f.col(i) = force.z() / N * Vec3(std::tan(angle) * out.x(), std::tan(angle) * out.y(), 1);
    }
    return this->balance(f, force);
  }

  /// J of the pulls, and if asked its gradient. Without a stand the value is infinite.
  /// `of_thrust`: how J goes with the force of each aircraft's rotors, the pulls held; for those who know how that depends on more than the pull.
  Look look(const Pulls& f, const Need& need, Pulls* slope = nullptr, Pulls* of_thrust = nullptr) const
  {
    Look         o;
    const double cable = m_.stiffness * m_.soft / (m_.stiffness + m_.soft), q = need.place * need.place, l2 = need.length * need.length;
    const double watt = 1 / std::sqrt(2 * m_.air * m_.disc), scale = std::max(need.force.norm(), 1.0) / N;
    std::array<Vec3, N> u;
    std::array<Vec6, N> b;
    std::array<double, N> beta, bend, along;
    Mat6 K = Mat6::Zero(), S = Mat6::Zero();
    for (int i = 0; i < N; ++i) {
      const Vec3   pull = f.col(i), &r = m_.hooks[i];
      const double T = std::max(pull.norm(), 1e-6), g = T / m_.length;
      o.tension[i] = T;
      u[i] = pull / T;
      b[i] << u[i], r.cross(u[i]);
      beta[i] = g * m_.soft / (g + m_.soft);
      bend[i] = m_.soft * m_.soft / ((g + m_.soft) * (g + m_.soft)) / m_.length;
      along[i] = q * (cable * cable - beta[i] * beta[i]) + l2 * cable * cable;
      const Mat6 bb = b[i] * b[i].transpose();
      K += beta[i] * square_[i] + (cable - beta[i]) * bb;
      S += q * beta[i] * beta[i] * square_[i] + along[i] * bb;
      const Mat3 turn = r * pull.transpose();
      K.template bottomRightCorner<3, 3>() += pull.dot(r) * Mat3::Identity() - 0.5 * (turn + turn.transpose());
    }
    S.template topLeftCorner<3, 3>() += need.unknown;
    S.template bottomRightCorner<3, 3>().diagonal().array() += need.lever * need.lever * need.unknown.trace() / 3;
    const Eigen::LLT<Mat6> root(K);
    if (root.info() != Eigen::Success) {
      return o;
    }
    const Mat6 C = root.solve(Mat6::Identity());
    const Mat6 CW = C * weight_, G = CW * C, M = C * S * C;
    o.stands = true, o.give = C;
    o.off = 1e4 * weight_.diagonal().dot(M.diagonal());
    double value = dials.price * o.off;
    const double by = dials.price * 1e4;
    Mat6 Kb = Mat6::Zero(), Sb = Mat6::Zero();
    if (slope != nullptr) {
      const Mat6 Y = CW * M;
      Kb = -by * (Y + Y.transpose());
      Sb = by * G;
    }
    std::array<Vec6, N> bb;
    Pulls fb = Pulls::Zero(), ub = Pulls::Zero();
    o.margin = 1e9;
    const auto kept = [&](double c, double watts) {
      double s;
      value += watts * barrier(c, dials.edge, s);
      o.margin = std::min(o.margin, c);
      return watts * s;
    };
    const auto keep = [&](double c) { return kept(c, dials.barrier); };
    const auto hard = [&](double c) { return kept(c, dials.solid); };
    const Vec3 heavy = m_.uav_mass * m_.gravity * need.up;
    for (int i = 0; i < N; ++i) {
      const Vec6   c = C * b[i], e = M * b[i];
      const double own = q + l2, a2 = cable * cable;
      const double var = std::max(a2 * b[i].dot(e) - 2 * a2 * cable * own * b[i].dot(c) + a2 * own, 1e-12);
      const double sigma = std::sqrt(var);
      o.sigma[i] = sigma;
      const Vec3   t = f.col(i) + heavy - need.on_uav[i];
      const double size = t.norm(), root_size = std::sqrt(size);
      const Vec3   z = t / size;
      o.power += watt * size * root_size;
      const double slack = keep((o.tension[i] - dials.sigmas * sigma) / scale);
      const double most = keep((m_.thrust_max - size - dials.sigmas * sigma) / 100);
      const double clear = hard(u[i].z() - m_.above), under = keep(u[i].dot(z) - 0.2588);
      const double level = m_.upright > 0 ? hard(z.dot(need.up) - m_.upright) : 0.0, least = m_.thrust_min > 0 ? keep((size - m_.thrust_min) / 100) : 0.0;
      if (slope != nullptr) {
        const Vec3 rotors = (1.5 * watt * root_size + (least - most) / 100) * z + under / size * (u[i] - u[i].dot(z) * z) + level / size * (need.up - need.up.dot(z) * z);
        if (of_thrust != nullptr) {
          of_thrust->col(i) = rotors;
        }
        fb.col(i) += rotors + slack / scale * u[i];
        ub.col(i) += clear * Vec3::UnitZ() + under * z;
        const double w = -(slack / scale + most / 100) * dials.sigmas / (2 * sigma);
        Kb += w * (-a2 * (c * e.transpose() + e * c.transpose()) + 2 * a2 * cable * own * c * c.transpose());
        Sb += w * a2 * c * c.transpose();
        bb[i] = w * (2 * a2 * e - 4 * a2 * cable * own * c);
      }
    }
    value += o.power;
    for (int i = 0; i < N; ++i) {
      for (int j = i + 1; j < N; ++j) {
        const Vec3   d = m_.hooks[i] - m_.hooks[j] + m_.length * (u[i] - u[j]);
        const double far = std::max(d.norm(), 1e-6), s = hard(far - m_.apart);
        if (slope != nullptr) {
          ub.col(i) += s * m_.length / far * d;
          ub.col(j) -= s * m_.length / far * d;
        }
        if (dials.crossing) {
          // where the two cables are nearest, x along one and y along the other
          const Vec3   h = m_.hooks[i] - m_.hooks[j];
          const double uu = u[i].dot(u[j]), hi = h.dot(u[i]), hj = h.dot(u[j]), sine2 = std::max(1 - uu * uu, 1e-9);
          double       x = std::clamp((uu * hj - hi) / sine2, 0.0, m_.length);
          const double y = std::clamp(hj + x * uu, 0.0, m_.length);
          x = std::clamp(y * uu - hi, 0.0, m_.length);
          const Vec3   gap = h + x * u[i] - y * u[j];
          const double wide = std::max(gap.norm(), 1e-6), c = hard(wide - m_.clear);
          if (slope != nullptr) {
            ub.col(i) += c * x / wide * gap;
            ub.col(j) -= c * y / wide * gap;
          }
        }
      }
    }
    o.value = value;
    if (slope != nullptr) {
      const Mat3   Kt = Kb.template bottomRightCorner<3, 3>();
      const double turned = Kt.trace();
      for (int i = 0; i < N; ++i) {
        const Vec3& r = m_.hooks[i];
        const Vec6  Kv = Kb * b[i], Sv = Sb * b[i];
        const double of_tension = bend[i] * (Kb.cwiseProduct(square_[i]).sum() - b[i].dot(Kv)) +
                                  2 * q * beta[i] * bend[i] * (Sb.cwiseProduct(square_[i]).sum() - b[i].dot(Sv));
        const Vec6 to = bb[i] + 2 * (cable - beta[i]) * Kv + 2 * along[i] * Sv;
        const Vec3 side = ub.col(i) + to.template head<3>() + Vec3(to.template tail<3>()).cross(r);
        slope->col(i) = fb.col(i) + of_tension * u[i] + (side - u[i].dot(side) * u[i]) / o.tension[i] + turned * r - Kt * r;
      }
    }
    return o;
  }

  struct Step
  {
    Look   look;
    double slope{0};        ///< W per N, of the free directions before the step
    double curve{0};        ///< the least curvature, W/N^2: where it goes through zero one formation turns into two
    double moved{0};        ///< N
  };

  /// One step of Newton in the free directions, never uphill: where J curves down it goes down there too. The pulls must carry the need already.
  Step newton(Pulls& f, const Need& need, double most = 1e9) const
  {
    Step  s;
    Pulls slope, other;
    s.look = this->look(f, need, &slope);
    if (!s.look.stands) {
      return s;
    }
    const Free g = null_.transpose() * slope.reshaped();
    s.slope = g.norm();
    Curve            h;
    constexpr double kBy = 1e-4;
    for (int k = 0; k < kFree; ++k) {
      Pulls beside = f;
      beside.reshaped() += kBy * null_.col(k);
      if (!this->look(beside, need, &other).stands) {
        return s;
      }
      h.col(k) = (null_.transpose() * other.reshaped() - g) / kBy;
    }
    const Eigen::SelfAdjointEigenSolver<Curve> eigen(0.5 * (h + h.transpose()));
    s.curve = eigen.eigenvalues()[0];
    const Free  along = eigen.eigenvectors().transpose() * g;
    const Free  by = -(along.array() / eigen.eigenvalues().array().abs().max(1e-3)).matrix();
    const Free  step = eigen.eigenvectors() * by;
    double      part = std::min(1.0, most / std::max(step.norm(), 1e-12));
    for (int tries = 0; tries < 12; ++tries, part *= 0.4) {
      Pulls next = f;
      next.reshaped() += part * null_ * step;
      const Look there = this->look(next, need);
      if (there.value < s.look.value + 1e-4 * part * g.dot(step)) {
        f = next, s.look = there, s.moved = part * step.norm();
        break;
      }
    }
    return s;
  }

  /// To the pass between two formations: plain Newton, which does not care for up or down. Off line.
  Step pass(Pulls& f, const Need& need, int steps = 200) const
  {
    Step s;
    for (int n = 0; n < steps; ++n) {
      Pulls slope, other;
      s.look = this->look(f, need, &slope);
      if (!s.look.stands) {
        return s;
      }
      const Free g = null_.transpose() * slope.reshaped();
      Curve      h;
      for (int k = 0; k < kFree; ++k) {
        Pulls beside = f;
        beside.reshaped() += 1e-4 * null_.col(k);
        this->look(beside, need, &other);
        h.col(k) = (null_.transpose() * other.reshaped() - g) / 1e-4;
      }
      const Eigen::SelfAdjointEigenSolver<Curve> eigen(0.5 * (h + h.transpose()));
      s.slope = g.norm(), s.curve = eigen.eigenvalues()[0];
      downs = (eigen.eigenvalues().array() < 0).count();
      way = null_ * eigen.eigenvectors().col(0);
      if (s.slope < 1e-7) {
        break;
      }
      // up along the direction that curves least, down along all others
      Free along = eigen.eigenvectors().transpose() * g;
      along.array() /= -eigen.eigenvalues().array().abs().max(1e-3);
      along[0] = -along[0];
      Free step = eigen.eigenvectors() * along;
      step *= std::min(1.0, 0.3 / std::max(step.norm(), 1e-12));
      f.reshaped() += null_ * step;
    }
    return s;
  }
  mutable int   downs{0};                                 ///< of the last pass: directions that curve down
  mutable Eigen::Matrix<double, kPulls, 1> way{Eigen::Matrix<double, kPulls, 1>::Zero()};  ///< the one that curves least

  /// To the end, off line.
  Step settle(Pulls& f, const Need& need, int steps = 100, double most = 4.0) const
  {
    Step s;
    for (int k = 0; k < steps; ++k) {
      s = this->newton(f, need, most);
      if (!s.look.stands || s.moved < 1e-7) {
        break;
      }
    }
    return s;
  }

private:
  Machine<N>                             m_;
  std::array<Mat6, N>                    square_;
  Mat6                                   weight_;
  Eigen::Matrix<double, kPulls, kFree>   null_;
  Eigen::Matrix<double, 6, kPulls>       wrench_;
  Eigen::Matrix<double, kPulls, 6>       back_;
};

/// The covariance of a wind of `wind` m/s RMS from any side, and of `heave` N up or down, beside a mass that is wrong by some part.
inline Mat3 anySide(double wind, double heave, double weight, double mass_off = 0.05 / 1.7320508, double air = 1.225, double area = 0.10)
{
  const double drag = 0.5 * air * area * wind * wind;
  return Vec3(drag * drag / 2, drag * drag / 2, heave * heave + mass_off * mass_off * weight * weight).asDiagonal();
}

template<int N>
Eigen::Matrix<double, N, 1> cones(const Eigen::Matrix<double, 3, N>& f)
{
  Eigen::Matrix<double, N, 1> c;
  for (int i = 0; i < N; ++i) {
    c[i] = std::acos(std::clamp(f(2, i) / f.col(i).norm(), -1.0, 1.0)) * 180 / M_PI;
  }
  return c;
}

}  // namespace slung_load::lab::crystal
