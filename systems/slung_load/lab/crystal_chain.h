#pragma once

/// @file
/// Chain: the formation along a whole flight, all at once. The load's motion is given; at each knot of the plan the pulls may change among the six free directions,
///     f_k = f0_k + Z sum_j B_j(k) c_j,      B: cubic splines, a coefficient every 0.4 s
/// and what is to be least is the sum of J over the knots, where the rotors also pay for what the change of the formation itself accelerates. Newton with the band of
/// slopes taken by differences: some ten steps of some ten milliseconds, where IPOPT with the load's motion free took minutes. So the flight can be thought over again
/// when mass and wind are known, before it or in it.

#include "crystal.h"

#include <vector>

namespace slung_load::lab::crystal {

struct ChainKnot
{
  Vec3                       load;    ///< place, world
  Mat3                       turn;    ///< of the load
  Need                       need;    ///< in its frame; on_uav holds the air and the acceleration on the plan
  Eigen::Matrix<double, 3, 4> base;   ///< pulls that carry the need, its frame
  Eigen::Matrix<double, 3, 4> hooks;  ///< of the aircraft on the plan, world, that the acceleration belongs to
};

class Chain
{
public:
  using Four = Crystal<4>;
  using Pulls = Four::Pulls;
  using Free = Four::Free;
  static constexpr int    kSpan = 8, kF = Four::kFree;
  static constexpr double kRest = 1e3;  ///< W/N^2

  Chain(const Machine<4>& machine, const Dials& dials) : crystal(machine, dials) {}

  Four                   crystal;
  std::vector<ChainKnot> knots;
  std::vector<Free>      c;             ///< coefficients
  double                 haste{0.03};   ///< W/N^2
  int                    held{3};       ///< the first so many stay as they are: the formation begins where it is
  double                 step{0.05};    ///< s
  int                    rounds{0};     ///< of the last solve
  double                 before{0}, after{0};
  int                    fallen{0};     ///< knots that did not stand at the start

  void start(std::vector<ChainKnot> all)
  {
    knots = std::move(all);
    c.assign((knots.size() - 1) / kSpan + 5, Free::Zero());
  }
  /// Begins at a knot with the changes that there are.
  Free changeAt(double k) const
  {
    k = std::clamp(k, 0.0, static_cast<double>(knots.size() - 1));
    const int    j = std::min(static_cast<int>(k / kSpan), static_cast<int>(c.size()) - 4);
    const auto   b = weights(k / kSpan - j);
    return b[0] * c[j] + b[1] * c[j + 1] + b[2] * c[j + 2] + b[3] * c[j + 3];
  }

  /// To the end. False if no better flight was found.
  bool solve(int most = 15)
  {
    const int n = static_cast<int>(c.size());
    std::vector<Free> g, other;
    double            value = this->cost(c, &g);
    before = value, rounds = 0;
    if (!std::isfinite(value)) {
      return false;
    }
    double damp = 1e-3;
    const int size = n * kF, band = 5 * kF;
    Eigen::MatrixXd h(size, size);
    for (int round = 0; round < most; ++round, ++rounds) {
      // every ninth coefficient at once: they do not meet
      h.setZero();
      constexpr int kApart = 9;
      for (int first = 0; first < kApart; ++first) {
        for (int d = 0; d < kF; ++d) {
          auto beside = c;
          for (int j = first; j < n; j += kApart) {
            beside[j][d] += 1e-4;
          }
          if (!std::isfinite(this->cost(beside, &other))) {
            return after = value, round > 0;
          }
          for (int j = first; j < n; j += kApart) {
            for (int i = std::max(0, j - 4); i <= std::min(n - 1, j + 4); ++i) {
              h.block<kF, 1>(i * kF, j * kF + d) = (other[i] - g[i]) / 1e-4;
            }
          }
        }
      }
      for (int i = 0; i < size; ++i) {  // symmetric
        for (int j = i + 1; j < std::min(size, i + band); ++j) {
          h(i, j) = h(j, i) = 0.5 * (h(i, j) + h(j, i));
        }
      }
      Eigen::VectorXd right(size);
      for (int j = 0; j < n; ++j) {
        right.segment<kF>(j * kF) = -g[j];
        if (j < held) {
          right.segment<kF>(j * kF).setZero();
          h.middleRows(j * kF, kF).setZero(), h.middleCols(j * kF, kF).setZero();
          h.block<kF, kF>(j * kF, j * kF).setIdentity();
        }
      }
      bool better = false;
      for (int tries = 0; tries < 12 && !better; ++tries) {
        Eigen::MatrixXd with = h;
        with.diagonal().array() += damp;
        const Eigen::VectorXd by = this->banded(with, right, band);
        if (by.size() == 0) {
          damp *= 6;
          continue;
        }
        auto next = c;
        double far = 0;
        for (int j = 0; j < n; ++j) {
          next[j] += by.segment<kF>(j * kF), far = std::max(far, by.segment<kF>(j * kF).norm());
        }
        const double there = far < 15 ? this->cost(next, nullptr) : std::numeric_limits<double>::infinity();
        if (there < value) {
          better = true, last_gain_ = value - there, c = next, value = there, damp = std::max(damp / 6, 1e-6);
        } else {
          damp *= 6;
        }
      }
      if (!better || last_gain_ < 1e-5 * value) {
        break;
      }
      value = this->cost(c, &g);
    }
    after = value;
    return after < before;
  }

  /// The mean of J over the knots, W, and its slope with the coefficients.
  double cost(const std::vector<Free>& with, std::vector<Free>* slope) const
  {
    const int    n = static_cast<int>(knots.size());
    const auto&  m = crystal.machine();
    const auto&  Z = crystal.null();
    aside_.resize(n), pull_.resize(n), grad_.resize(n), rotor_.resize(n);
    for (int k = 0; k < n; ++k) {
      const int  j = std::min(k / kSpan, static_cast<int>(with.size()) - 4);
      const auto b = weights(static_cast<double>(k) / kSpan - j);
      const Free z = b[0] * with[j] + b[1] * with[j + 1] + b[2] * with[j + 2] + b[3] * with[j + 3];
      pull_[k] = knots[k].base;
      pull_[k].reshaped() += Z * z;
      for (int i = 0; i < 4; ++i) {
        aside_[k].col(i) = knots[k].load + knots[k].turn * (m.hooks[i] + m.length * pull_[k].col(i).normalized()) - knots[k].hooks.col(i);
      }
    }
    double value = 0;
    const double by = m.uav_mass / (step * step);
    for (int k = 0; k < n; ++k) {
      Need need = knots[k].need;
      if (k > 0 && k + 1 < n) {
        const Pulls bend = by * knots[k].turn.transpose() * (aside_[k + 1] - 2 * aside_[k] + aside_[k - 1]);
        for (int i = 0; i < 4; ++i) {
          need.on_uav[i] -= bend.col(i);
        }
      }
      const auto o = crystal.look(pull_[k], need, slope != nullptr ? &grad_[k] : nullptr, slope != nullptr ? &rotor_[k] : nullptr);
      if (!o.stands) {
        return std::numeric_limits<double>::infinity();
      }
      value += o.value / n;
    }
    // at the end it comes to rest: the last six coefficients alike, so that nothing is won by an end that nobody looks at
    const int last = static_cast<int>(with.size()) - 1;
    for (int j = last - 4; j <= last; ++j) {
      value += 0.5 * kRest * (with[j] - with[j - 1]).squaredNorm();
    }
    if (held == 0) {  // so does the beginning, where it is free
      for (int j = 1; j <= 4; ++j) {
        value += 0.5 * kRest * (with[j] - with[j - 1]).squaredNorm();
      }
    }
    // and no haste that the knots do not see: the third differences are what an aircraft's turning would have to follow
    for (int j = 3; j <= last; ++j) {
      value += 0.5 * haste * (with[j] - 3 * with[j - 1] + 3 * with[j - 2] - with[j - 3]).squaredNorm();
    }
    if (slope == nullptr) {
      return value;
    }
    slope->assign(with.size(), Free::Zero());
    for (int j = last - 4; j <= last; ++j) {
      const Free d = kRest * (with[j] - with[j - 1]);
      (*slope)[j] += d, (*slope)[j - 1] -= d;
    }
    for (int j = 1; held == 0 && j <= 4; ++j) {
      const Free d = kRest * (with[j] - with[j - 1]);
      (*slope)[j] += d, (*slope)[j - 1] -= d;
    }
    for (int j = 3; j <= last; ++j) {
      const Free d = haste * (with[j] - 3 * with[j - 1] + 3 * with[j - 2] - with[j - 3]);
      (*slope)[j] += d, (*slope)[j - 1] -= 3 * d, (*slope)[j - 2] += 3 * d, (*slope)[j - 3] -= d;
    }
    for (int k = 0; k < n; ++k) {
      // what the place of the hooks at this knot does to the rotors here and beside
      Pulls of_place = Pulls::Zero();
      if (k > 0 && k + 1 < n) {
        of_place -= 2 * by * knots[k].turn * rotor_[k];
      }
      if (k > 1) {
        of_place += by * knots[k - 1].turn * rotor_[k - 1];
      }
      if (k + 2 < n) {
        of_place += by * knots[k + 1].turn * rotor_[k + 1];
      }
      Pulls all = grad_[k];
      for (int i = 0; i < 4; ++i) {
        const double T = pull_[k].col(i).norm();
        const Vec3   u = pull_[k].col(i) / T, at = knots[k].turn.transpose() * of_place.col(i);
        all.col(i) += m.length / T * (at - u.dot(at) * u);
      }
      const Free to = Z.transpose() * all.reshaped() / n;
      const int  j = std::min(k / kSpan, static_cast<int>(with.size()) - 4);
      const auto b = weights(static_cast<double>(k) / kSpan - j);
      for (int i = 0; i < 4; ++i) {
        (*slope)[j + i] += b[i] * to;
      }
    }
    return value;
  }

private:
  static std::array<double, 4> weights(double s)
  {
    const double r = 1 - s, s2 = s * s, s3 = s2 * s;
    return {r * r * r / 6, (3 * s3 - 6 * s2 + 4) / 6, (-3 * s3 + 3 * s2 + 3 * s + 1) / 6, s3 / 6};
  }

  /// Cholesky within a band; nothing when it is not positive definite.
  static Eigen::VectorXd banded(Eigen::MatrixXd& a, Eigen::VectorXd b, int band)
  {
    const int n = static_cast<int>(a.rows());
    for (int j = 0; j < n; ++j) {
      const int from = std::max(0, j - band + 1), to = std::min(n, j + band);
      const double d = a(j, j) - a.row(j).segment(from, j - from).squaredNorm();
      if (!(d > 1e-12)) {
        return {};
      }
      a(j, j) = std::sqrt(d);
      const int below = to - j - 1;
      if (below > 0) {
        a.col(j).segment(j + 1, below).noalias() -= a.block(j + 1, from, below, j - from) * a.row(j).segment(from, j - from).transpose();
        a.col(j).segment(j + 1, below) /= a(j, j);
      }
      for (int i = j + band; i < n; ++i) {
        break;
      }
    }
    for (int j = 0; j < n; ++j) {
      const int from = std::max(0, j - band + 1);
      b[j] = (b[j] - a.row(j).segment(from, j - from).dot(b.segment(from, j - from))) / a(j, j);
    }
    for (int j = n - 1; j >= 0; --j) {
      const int below = std::min(n, j + band) - j - 1;
      b[j] = (b[j] - a.col(j).segment(j + 1, below).dot(b.segment(j + 1, below))) / a(j, j);
    }
    return b;
  }

  mutable std::vector<Pulls> aside_, pull_, grad_, rotor_;
  double                     last_gain_{0};
};

}  // namespace slung_load::lab::crystal
