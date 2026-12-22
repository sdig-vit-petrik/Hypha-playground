#pragma once

/// @file
/// ErrorState: a Kalman filter over the error of an estimate that is more than a vector, since it holds an attitude.
///
/// X says how many errors it has (kErrors), what it is when moved by an error, and by which error another differs from it.
/// The slopes are taken numerically: what the filters expect is then written once, as they expect it.

#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <cmath>
#include <limits>

namespace slung_load {

/// The turn by the rotation vector @p v.
inline Eigen::Quaterniond turnBy(const Eigen::Vector3d& v)
{
  const double angle = v.norm();
  const double half = angle > 1e-9 ? std::sin(angle / 2) / angle : 0.5;
  return Eigen::Quaterniond(std::cos(angle / 2), half * v.x(), half * v.y(), half * v.z());
}

/// The rotation vector of a turn, the short way round.
inline Eigen::Vector3d rotationVector(Eigen::Quaterniond q)
{
  if (q.w() < 0) {
    q.coeffs() *= -1;
  }
  const double sine = q.vec().norm();
  return sine > 1e-9 ? Eigen::Vector3d(2 * std::atan2(sine, q.w()) / sine * q.vec()) : Eigen::Vector3d(2 * q.vec());
}

template<class X>
struct ErrorState
{
  static constexpr int kErrors = X::kErrors;
  using Error = Eigen::Matrix<double, kErrors, 1>;
  using Covariance = Eigen::Matrix<double, kErrors, kErrors>;

  X          x{};
  Covariance p{Covariance::Zero()};

  /// Moves the estimate on by @p next, which adds errors of the variances @p noise.
  template<class Next>
  void predict(const Next& next, const Error& noise)
  {
    const X    after = next(x);
    Covariance f;
    for (int j = 0; j < kErrors; ++j) {
      f.col(j) = (next(x.moved(kSmall * Error::Unit(j))).from(after) - next(x.moved(-kSmall * Error::Unit(j))).from(after)) / (2 * kSmall);
    }
    x = after;
    p = f * p * f.transpose();
    p.diagonal() += noise;
  }

  /// Takes a measurement in. @p residual gives what was measured less what an estimate expects; @p deviation is that of the
  /// measurement. One that is more than @p most of its expected deviations off is not taken in: false.
  template<int M, class Residual>
  bool correct(const Residual& residual, const Eigen::Matrix<double, M, 1>& deviation,
               double most = std::numeric_limits<double>::infinity())
  {
    Eigen::Matrix<double, M, kErrors> h;
    for (int j = 0; j < kErrors; ++j) {
      h.col(j) = (residual(x.moved(-kSmall * Error::Unit(j))) - residual(x.moved(kSmall * Error::Unit(j)))) / (2 * kSmall);
    }
    const Eigen::Matrix<double, M, M>       r = deviation.cwiseAbs2().asDiagonal();
    const Eigen::Matrix<double, M, M>       s = h * p * h.transpose() + r;
    const Eigen::Matrix<double, M, 1>       off = residual(x);
    if (std::sqrt(off.dot(s.ldlt().solve(off)) / M) > most) {
      return false;
    }
    const Eigen::Matrix<double, kErrors, M> gain = s.ldlt().solve(h * p).transpose();
    x = x.moved(gain * off);
    const Covariance keep = Covariance::Identity() - gain * h;
    p = keep * p * keep.transpose() + gain * r * gain.transpose();
    return true;
  }

private:
  static constexpr double kSmall = 1e-5;
};

}  // namespace slung_load
